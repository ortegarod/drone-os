#include <gtest/gtest.h>

#include <array>
#include <functional>
#include <optional>
#include <vector>

#include "drone_patrol/plain_check_registrar.hpp"
#include "drone_patrol/registration_watch.hpp"

using drone_patrol::PlainCheckRegistrar;
using drone_patrol::RegistrationWatch;
using Reply = PlainCheckRegistrar::Reply;

TEST(PlainCheckRegistrarTest, RegistersAndAnswersUnderTheGivenId) {
  PlainCheckRegistrar r;
  EXPECT_FALSE(r.answerId());
  const auto send = r.tick(0.0, false, 11);
  ASSERT_TRUE(send);
  EXPECT_EQ(send->request_id, 11u);
  EXPECT_FALSE(r.tick(0.1, false, 12));                       // one request at a time
  EXPECT_EQ(r.replyReceived(99, true, 5, 0.15), Reply::Ignored);   // another component's reply
  EXPECT_EQ(r.replyReceived(11, true, 3, 0.2), Reply::Registered);
  ASSERT_TRUE(r.answerId());
  EXPECT_EQ(*r.answerId(), 3);
  EXPECT_FALSE(r.tick(0.3, false, 13));
  EXPECT_EQ(r.unregisterOnStop(), std::optional<int>(3));
}

TEST(PlainCheckRegistrarTest, ALostIdIsReplacedAtOnceAndNeverAnsweredOrUnregisteredAgain) {
  PlainCheckRegistrar r;
  r.tick(0.0, false, 1);
  r.replyReceived(1, true, 1, 0.1);
  const auto send = r.tick(5.0, true, 2);   // the watch says PX4 may have dropped id 1
  ASSERT_TRUE(send);                        // replacement requested in the same tick: no delay, no unregister first
  EXPECT_FALSE(r.answerId());               // id 1 may belong to someone else by now
  EXPECT_FALSE(r.unregisterOnStop());       // a stop now sends no unregister for id 1 either
  EXPECT_EQ(r.replacedId(), std::optional<int>(1));
  EXPECT_EQ(r.replyReceived(2, true, 1, 5.05), Reply::Registered);   // PX4 may hand out the same slot again
  EXPECT_EQ(r.answerId(), std::optional<int>(1));
}

TEST(PlainCheckRegistrarTest, NoReplyResendsWithANewRequestId) {
  PlainCheckRegistrar r;
  ASSERT_TRUE(r.tick(0.0, false, 1));
  EXPECT_FALSE(r.tick(0.9, false, 2));
  const auto again = r.tick(1.0, false, 3);
  ASSERT_TRUE(again);
  EXPECT_EQ(again->request_id, 3u);
  EXPECT_EQ(r.replyReceived(1, true, 4, 1.1), Reply::Ignored);   // late answer to the first request
  EXPECT_FALSE(r.answerId());
}

TEST(PlainCheckRegistrarTest, ARefusalIsRetriedAfterADelay) {
  PlainCheckRegistrar r;
  r.tick(0.0, false, 1);
  EXPECT_EQ(r.replyReceived(1, false, -1, 0.1), Reply::Refused);   // e.g. armed on hardware
  EXPECT_FALSE(r.tick(0.5, false, 2));
  EXPECT_TRUE(r.tick(1.2, false, 3));
}

// ---- PX4 v1.18 ExternalChecks / ModeManagement, as far as plain checks go ----
// Lowest free slot (externalChecks.cpp:56-82); 300 ms cycle, a reply counts within the cycle and resets the miss
// count, on the 4th miss a plain check is removed (:225-283); unregister removes the slot it names (:84-99).
struct Px4Model
{
  struct Slot { bool valid{false}; int misses{0}; bool replied{false}; };
  std::array<Slot, 8> slots{};
  int add()
  {
    for (int i = 0; i < 8; ++i) {
      if (!slots[i].valid) {slots[i] = Slot{true, 0, false}; return i;}
    }
    return -1;
  }
  void unregister(int i) {if (i >= 0 && i < 8) {slots[i].valid = false;}}
  void reply(int i) {if (i >= 0 && i < 8 && slots[i].valid) {slots[i].replied = true;}}
  void endCycle()
  {
    for (auto & s : slots) {
      if (!s.valid) {continue;}
      s.misses = s.replied ? 0 : s.misses + 1;
      s.replied = false;
      if (s.misses > 3) {s.valid = false;}
    }
  }
  int validCount() const
  {
    int n = 0;
    for (const auto & s : slots) {n += s.valid;}
    return n;
  }
};

// One process's DAA check: registrar + watch, driven like daa_arming_check.hpp.
struct Proc
{
  PlainCheckRegistrar reg;
  RegistrationWatch watch{"DAA arming check"};
  std::optional<uint64_t> pending_send;
  uint64_t next_id{1};
  double last_run{-1.0};
  bool stalled{false};

  void tick(double now)
  {
    if (stalled) {return;}
    watch.ranAfter(last_run < 0.0 ? 0.0 : now - last_run);
    last_run = now;
    const bool lost = watch.lost();
    if (lost && reg.answerId()) {watch.unregistered();}
    if (const auto s = reg.tick(now, lost, next_id++)) {pending_send = s->request_id;}
  }
  void request(uint8_t id, double now, Px4Model & px4)
  {
    if (stalled || !reg.answerId()) {return;}
    watch.ranAfter(now - last_run);
    last_run = now;
    watch.requestSeen(id, now);
    if (watch.lost()) {return;}
    px4.reply(*reg.answerId());
    watch.replied();
  }
  void handleRegistration(Px4Model & px4, double now)
  {
    if (!pending_send) {return;}
    const int slot = px4.add();
    if (reg.replyReceived(*pending_send, slot >= 0, slot, now) == Reply::Registered) {watch.registered(now);}
    pending_send.reset();
  }
};

// drone_patrol's process stops for 3 s (the forced drop of the field test): PX4 drops its check, but drone_landing's
// stays, and drone_patrol's comes back without removing anything. PX4 holds a DAA check in every cycle.
TEST(PlainCheckRegistrarTest, TwoProcessesKeepADaaCheckInPx4ThroughAStallOfEither) {
  for (int stalled_proc = 0; stalled_proc < 2; ++stalled_proc) {
    Px4Model px4;
    const int mode_slot = px4.add();   // PATROL's own check, answered on the other thread of the process
    std::array<Proc, 2> p;
    uint8_t req = 0;
    int min_valid_plain = 99;
    for (int step = 0; step < 600; ++step) {   // 10 ms steps: 6 s
      const double t = step * 0.01;
      p[stalled_proc].stalled = t >= 1.0 && t < 4.0;
      if (step % 10 == 0) {for (auto & q : p) {q.tick(t);}}
      for (auto & q : p) {q.handleRegistration(px4, t);}
      if (step % 30 == 0) {
        if (step > 0) {px4.endCycle();}
        ++req;
        for (auto & q : p) {q.request(req, t, px4);}
        px4.reply(mode_slot);
      }
      if (t >= 0.5) {min_valid_plain = std::min(min_valid_plain, px4.validCount() - (px4.slots[mode_slot].valid ? 1 : 0));}
    }
    EXPECT_GE(min_valid_plain, 1) << "stalled process " << stalled_proc;
    // The stalled one was dropped by PX4 (fail-open had it been alone), noticed it and is registered again.
    EXPECT_TRUE(p[stalled_proc].reg.replacedId().has_value());
    EXPECT_TRUE(p[stalled_proc].reg.answerId().has_value());
    EXPECT_TRUE(px4.slots[mode_slot].valid);
  }
}

// Why no unregister for a dropped id: the slot PX4 freed is handed to the next registration, and an unregister for
// it removes that one instead (no name check for plain checks, ModeManagement.cpp:365-367).
TEST(PlainCheckRegistrarTest, UnregisteringADroppedIdWouldRemoveSomeoneElsesCheck) {
  Px4Model px4;
  const int a = px4.add();
  for (int i = 0; i < 4; ++i) {px4.endCycle();}   // A missed 4 replies: dropped
  ASSERT_FALSE(px4.slots[a].valid);
  const int b = px4.add();                        // another process registers meanwhile
  EXPECT_EQ(b, a);
  px4.unregister(a);                              // what the old break-then-make re-registration sent
  EXPECT_EQ(px4.validCount(), 0);
}
