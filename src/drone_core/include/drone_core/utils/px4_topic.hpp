#pragma once

#include <string>
#include <type_traits>

// PX4 uXRCE-DDS topic name for message type T. Since PX4 v1.16 a versioned message (one that defines
// MESSAGE_VERSION, msg/versioned/) is bridged as "<topic>_v<N>" when N != 0: PX4 v1.18
// uxrce_dds_client/utilities.hpp:35-48 and dds_topics.h.em:46-60. This is the suffix recipe of PX4's
// docs (docs/en/ros2/px4_ros2_msg_translation_node.md, "In ROS Applications") and of
// px4_ros2::getMessageNameVersion (px4-ros2-interface-lib utils/message_version.hpp), so that
// drone_core, which doesn't link the lib, names topics the same way as drone_patrol and drone_landing.
namespace drone_core {

template <typename T, typename = void>
struct HasPx4MessageVersion : std::false_type {};

template <typename T>
struct HasPx4MessageVersion<T, std::void_t<decltype(T::MESSAGE_VERSION)>> : std::true_type {};

// "_v<N>" for a versioned message with N != 0, else "".
template <typename T>
std::string px4_topic_suffix()
{
    if constexpr (HasPx4MessageVersion<T>::value) {
        if (T::MESSAGE_VERSION != 0) {
            return "_v" + std::to_string(T::MESSAGE_VERSION);
        }
    }
    return "";
}

template <typename T>
std::string px4_topic(const std::string& ns, const std::string& path)
{
    return ns + path + px4_topic_suffix<T>();
}

}  // namespace drone_core
