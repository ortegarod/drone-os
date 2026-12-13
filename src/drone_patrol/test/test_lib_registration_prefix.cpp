// drone_patrol and drone_landing register with the drone's own PX4 through px4_ros2 release/1.18, handing it the node
// itself and the drone's topic prefix (1.4.0 needed a per-drone sub-node: its registration waited on the node-relative
// fmu/out/vehicle_status, fixed upstream in 61694d3; release/1.18 mode.cpp:92, mode_executor.cpp:63). They skip the
// lib's own FMU wait and message check (the check's result is cached once per process, lib mode.cpp:414-420, so one
// timeout would fail every later attempt) and run px4_ros2::messageCompatibilityCheck themselves before each attempt.
// These tests check, next to a "drone1" PX4 in the node's own namespace, that both go to "drone2"'s PX4 only.
#include <gtest/gtest.h>

#include <px4_msgs/msg/message_format_request.hpp>
#include <px4_msgs/msg/message_format_response.hpp>
#include <px4_msgs/msg/register_ext_component_reply.hpp>
#include <px4_msgs/msg/register_ext_component_request.hpp>
#include <px4_ros2/components/message_compatibility_check.hpp>
#include <px4_ros2/components/mode.hpp>
#include <px4_ros2/components/mode_executor.hpp>
#include <px4_ros2/utils/message_version.hpp>

#include <atomic>
#include <chrono>
#include <future>
#include <thread>

using namespace std::chrono_literals;

namespace
{

constexpr char kNs[] = "/libnode_test";                         // the patrol/landing node's namespace ("/" onboard)
constexpr char kDrone1[] = "/libnode_test/";                    // drone1's PX4 = the node's own namespace
constexpr char kDrone2[] = "/libnode_test/px4_1/";              // drone2's PX4

class TestMode : public px4_ros2::ModeBase
{
public:
  TestMode(rclcpp::Node & node, const std::string & prefix)
  : ModeBase(node, Settings{"LIBNODE_TEST"}, prefix)
  {
    setSkipMessageCompatibilityCheck();
  }
  void onActivate() override {}
  void onDeactivate() override {}
};

class TestExecutor : public px4_ros2::ModeExecutorBase
{
public:
  TestExecutor(TestMode & mode)
  : ModeExecutorBase(Settings{}, mode)
  {
    setSkipMessageCompatibilityCheck();
  }
  void onActivate() override {}
  void onDeactivate(DeactivateReason) override {}
};

template<typename T>
std::string topic(const std::string & prefix, const std::string & name)
{
  return prefix + name + px4_ros2::getMessageNameVersion<T>();
}

// One PX4: notes each message format request and answers it with a protocol mismatch, and notes each registration
// request and refuses it, so the lib stops right after asking.
class FakePx4
{
public:
  FakePx4(const std::string & name, const std::string & prefix)
  : _node(std::make_shared<rclcpp::Node>(name))
  {
    using px4_msgs::msg::MessageFormatRequest;
    using px4_msgs::msg::MessageFormatResponse;
    using px4_msgs::msg::RegisterExtComponentReply;
    using px4_msgs::msg::RegisterExtComponentRequest;
    _resp_pub = _node->create_publisher<MessageFormatResponse>(
      topic<MessageFormatResponse>(prefix, "fmu/out/message_format_response"), rclcpp::QoS(1).best_effort());
    _req_sub = _node->create_subscription<MessageFormatRequest>(
      topic<MessageFormatRequest>(prefix, "fmu/in/message_format_request"), rclcpp::QoS(1).best_effort(),
      [this](MessageFormatRequest::SharedPtr req) {
        ++format_requests;
        MessageFormatResponse r;
        r.protocol_version = req->protocol_version + 1;
        r.topic_name = req->topic_name;
        _resp_pub->publish(r);
      });
    _reg_reply_pub = _node->create_publisher<RegisterExtComponentReply>(
      topic<RegisterExtComponentReply>(prefix, "fmu/out/register_ext_component_reply"), rclcpp::QoS(1).best_effort());
    _reg_sub = _node->create_subscription<RegisterExtComponentRequest>(
      topic<RegisterExtComponentRequest>(prefix, "fmu/in/register_ext_component_request"), rclcpp::QoS(10),
      [this](RegisterExtComponentRequest::SharedPtr req) {
        ++register_requests;
        RegisterExtComponentReply r{};
        r.request_id = req->request_id;
        r.name = req->name;
        r.px4_ros2_api_version = req->px4_ros2_api_version;
        r.success = false;
        _reg_reply_pub->publish(r);
      });
    _exec.add_node(_node);
    _spin = std::thread([this]() {_exec.spin();});
  }
  ~FakePx4() {_exec.cancel(); _spin.join();}
  std::atomic<int> format_requests{0};
  std::atomic<int> register_requests{0};

private:
  rclcpp::Node::SharedPtr _node;
  rclcpp::Publisher<px4_msgs::msg::MessageFormatResponse>::SharedPtr _resp_pub;
  rclcpp::Subscription<px4_msgs::msg::MessageFormatRequest>::SharedPtr _req_sub;
  rclcpp::Publisher<px4_msgs::msg::RegisterExtComponentReply>::SharedPtr _reg_reply_pub;
  rclcpp::Subscription<px4_msgs::msg::RegisterExtComponentRequest>::SharedPtr _reg_sub;
  rclcpp::executors::SingleThreadedExecutor _exec;
  std::thread _spin;
};

class LibRegistrationPrefixTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {if (!rclcpp::ok()) {rclcpp::init(0, nullptr);}}
  rclcpp::Node::SharedPtr node()
  {
    return std::make_shared<rclcpp::Node>("patrol", kNs);
  }
};

}  // namespace

TEST_F(LibRegistrationPrefixTest, CompatibilityCheckAsksTheDronesOwnPx4) {
  FakePx4 drone1("fake_px4_drone1", kDrone1);
  FakePx4 drone2("fake_px4_drone2", kDrone2);
  auto n = node();
  const auto t0 = std::chrono::steady_clock::now();
  EXPECT_FALSE(px4_ros2::messageCompatibilityCheck(*n, {{"fmu/in/vehicle_command"}}, kDrone2));   // mismatch
  EXPECT_GT(drone2.format_requests, 0);
  EXPECT_EQ(drone1.format_requests, 0);
  EXPECT_LT(std::chrono::steady_clock::now() - t0, 10s);
}

TEST_F(LibRegistrationPrefixTest, ModeAndExecutorRegisterWithTheDronesOwnPx4) {
  FakePx4 drone1("fake_px4_drone1r", kDrone1);
  FakePx4 drone2("fake_px4_drone2r", kDrone2);
  auto n = node();
  {
    TestMode mode(*n, kDrone2);
    auto done = std::async(std::launch::async, [&]() {return mode.doRegister();});
    EXPECT_FALSE(done.get());                                   // refused by the fake
  }
  EXPECT_GT(drone2.register_requests, 0);
  EXPECT_EQ(drone1.register_requests, 0);
  drone2.register_requests = 0;
  {
    TestMode mode(*n, kDrone2);
    TestExecutor executor(mode);
    auto done = std::async(std::launch::async, [&]() {return executor.doRegister();});
    EXPECT_FALSE(done.get());
  }
  EXPECT_GT(drone2.register_requests, 0);
  EXPECT_EQ(drone1.register_requests, 0);
}
