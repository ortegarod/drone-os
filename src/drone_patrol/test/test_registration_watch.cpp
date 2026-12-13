#include <gtest/gtest.h>

#include "drone_patrol/registration_watch.hpp"

using drone_patrol::RegistrationAction;
using drone_patrol::RegistrationWatch;
using drone_patrol::px4_mode_missing;
using drone_patrol::registration_action;

// Request ids every 0.3 s from `id`, each answered (reply before or after our own subscription saw it).
static double answered(RegistrationWatch & w, uint8_t & id, double t, int n, bool reply_first)
{
  for (int i = 0; i < n; ++i, ++id, t += 0.3) {
    if (reply_first) {w.replied(); w.requestSeen(id, t);} else {w.requestSeen(id, t); w.replied();}
  }
  return t;
}

TEST(RegistrationWatchTest, AnsweredRequestsKeepItInForce) {
  for (bool reply_first : {false, true}) {
    RegistrationWatch w("DAA arming check");
    w.registered(0.0);
    uint8_t id = 250;   // wraps through 255 -> 0
    answered(w, id, 0.1, 40, reply_first);
    EXPECT_TRUE(w.inForce());
    EXPECT_EQ(w.problem(), "");
  }
}

TEST(RegistrationWatchTest, OneLostRequestIsNotADrop) {
  RegistrationWatch w("DAA arming check");
  w.registered(0.0);
  uint8_t id = 1;
  double t = answered(w, id, 0.1, 5, true);
  ++id; t += 0.3;                         // one request never reached us
  answered(w, id, t, 5, true);
  EXPECT_TRUE(w.inForce());
}

TEST(RegistrationWatchTest, ThreeMissedRequestsInARowCountAsDropped) {
  // PX4 v1.18 drops after 4 misses; 3 plus a late fourth already do it (externalChecks.cpp:225-283), so 3 is enough.
  for (bool reply_first : {false, true}) {
    RegistrationWatch w("DAA arming check");
    w.registered(0.0);
    uint8_t id = 1;
    double t = answered(w, id, 0.1, 5, reply_first);
    w.requestSeen(id++, t); t += 0.3;     // unanswered
    w.requestSeen(id++, t); t += 0.3;     // unanswered
    w.requestSeen(id++, t); t += 0.3;     // unanswered
    if (!reply_first) {w.requestSeen(id++, t); t += 0.3;}   // seen before its reply goes out
    EXPECT_TRUE(w.lost());
    EXPECT_NE(w.problem().find("PX4 dropped the DAA arming check"), std::string::npos) << w.problem();
    answered(w, id, t, 10, reply_first);  // replies again: PX4 never takes a dropped check back
    EXPECT_TRUE(w.lost());
    EXPECT_FALSE(w.inForce());
  }
}

TEST(RegistrationWatchTest, StalledNodeSeesTheRequestIdJump) {
  // SIGSTOP for 3 s: the depth-1 subscription then delivers only the newest request.
  RegistrationWatch w("DAA arming check");
  w.registered(0.0);
  uint8_t id = 10;
  double t = answered(w, id, 0.1, 3, false);
  w.requestSeen(static_cast<uint8_t>(id + 9), t + 2.7);
  EXPECT_TRUE(w.lost());
}

TEST(RegistrationWatchTest, LongSilenceCountsEvenWhenTheIdWrapped) {
  RegistrationWatch w("DAA arming check");
  w.registered(0.0);
  uint8_t id = 10;
  double t = answered(w, id, 0.1, 3, false);
  w.requestSeen(id, t + 256 * 0.3);       // 256 requests later the id is the same again
  EXPECT_TRUE(w.lost());
}

TEST(RegistrationWatchTest, StallOfTheNodeItselfCountsBeforeAnyMessage) {
  // After SIGCONT the node's timer can run before the queued request arrives; the stall alone is enough.
  RegistrationWatch w("DAA arming check");
  w.registered(0.0);
  w.ranAfter(0.2);
  w.ranAfter(0.9);
  EXPECT_TRUE(w.inForce());
  w.ranAfter(3.0);
  EXPECT_TRUE(w.lost());
  EXPECT_EQ(w.problem(), "PX4 dropped the DAA arming check (node stalled 3.0 s)");
}

TEST(RegistrationWatchTest, ReRegistrationClearsTheDrop) {
  RegistrationWatch w("DAA arming check");
  w.registered(0.0);
  w.markLost("DAA arming check dropped with the PATROL mode");
  EXPECT_TRUE(w.lost());
  EXPECT_EQ(w.problem(), "DAA arming check dropped with the PATROL mode");
  w.unregistered();
  EXPECT_FALSE(w.inForce());
  EXPECT_EQ(w.problem(), "DAA arming check not registered with PX4");
  w.registered(10.0);
  EXPECT_TRUE(w.inForce());
  uint8_t id = 200;   // ids from before the re-registration don't count
  w.requestSeen(id, 10.1);
  w.replied();
  EXPECT_TRUE(w.inForce());
}

TEST(RegistrationWatchTest, Px4FlagForTheModeAfterTheGrace) {
  RegistrationWatch w("PATROL mode");
  EXPECT_FALSE(w.lost());                 // not registered yet: not "lost", just not in force
  EXPECT_FALSE(w.inForce());
  w.registered(100.0);
  w.px4Flag(true, 100.5);                 // PX4's first all-false reply / older failsafe_flags
  EXPECT_TRUE(w.inForce());
  w.px4Flag(false, 101.0);
  w.px4Flag(true, 103.0);                 // still inside the 3.5 s grace
  EXPECT_TRUE(w.inForce());
  w.px4Flag(true, 104.0);
  EXPECT_TRUE(w.lost());
  EXPECT_EQ(w.problem(), "PX4 dropped the PATROL mode (unregistered or unresponsive)");
  w.px4Flag(false, 104.5);                // PX4 took an unresponsive mode back (armed, externalChecks.cpp:243-246)
  EXPECT_TRUE(w.inForce());
}

TEST(RegistrationWatchTest, ModeBitInFailsafeFlags) {
  EXPECT_TRUE(px4_mode_missing(1u << 23, 23));
  EXPECT_FALSE(px4_mode_missing(1u << 24, 23));
  EXPECT_FALSE(px4_mode_missing(0xffffffffu, -1));
  EXPECT_FALSE(px4_mode_missing(0xffffffffu, 32));
}

TEST(RegistrationWatchTest, ReRegisterOnlyWhenPx4SaysDisarmed) {
  EXPECT_EQ(registration_action(false, false, 0.1), RegistrationAction::None);
  EXPECT_EQ(registration_action(true, false, 0.1), RegistrationAction::Reregister);
  EXPECT_EQ(registration_action(true, true, 0.1), RegistrationAction::Alert);     // armed: PX4 refuses it anyway
  EXPECT_EQ(registration_action(true, false, -1.0), RegistrationAction::Alert);   // no vehicle_status yet
  EXPECT_EQ(registration_action(true, false, 3.5), RegistrationAction::Alert);    // stale vehicle_status
}

TEST(RegistrationWatchTest, ConfirmedModeIsInForceOnlyOncePx4SaysSo) {
  RegistrationWatch w("LZ_CHECK mode");
  w.requirePx4Confirmation();
  w.registered(0.0);
  w.ran(0.1);
  EXPECT_FALSE(w.inForce());                       // registered, PX4 hasn't said anything yet
  EXPECT_EQ(w.problem(), "LZ_CHECK mode waiting for PX4 to confirm it");
  w.px4Flag(false, 0.5);
  EXPECT_FALSE(w.inForce());                       // inside the grace: may be from before the registration
  w.px4Flag(false, 3.6);
  EXPECT_TRUE(w.inForce());
  EXPECT_EQ(w.problem(), "");
  EXPECT_FALSE(w.lost());                          // waiting is never a drop: no re-registration
}

TEST(RegistrationWatchTest, AfterAStallTheModeWaitsForPx4AgainBeforeReportingRegistered) {
  RegistrationWatch w("LZ_CHECK mode");
  w.requirePx4Confirmation();
  w.registered(0.0);
  double t = 3.6;
  for (; t < 7.0; t += 0.1) {w.ran(t); w.px4Flag(false, t);}
  ASSERT_TRUE(w.inForce());
  // 3 s stall: PX4 flagged the mode meanwhile, its flag is still queued when the node's timer runs again.
  t += 3.0;
  w.ran(t);
  EXPECT_FALSE(w.inForce());                       // before: "registered" from the pre-stall sample (up to 100 ms)
  EXPECT_FALSE(w.lost());
  w.px4Flag(true, t + 0.01);                       // the queued sample
  EXPECT_TRUE(w.lost());
  w.px4Flag(false, t + 0.3);                       // PX4 took the mode back after our reply
  w.ran(t + 0.35);
  EXPECT_TRUE(w.inForce());
}

TEST(RegistrationWatchTest, Px4SampleHandledFirstAfterAStallStillCounts) {
  RegistrationWatch w("LZ_CHECK mode");
  w.requirePx4Confirmation();
  w.registered(0.0);
  w.ran(3.9);
  w.px4Flag(false, 4.0);
  w.ran(4.1);
  ASSERT_TRUE(w.inForce());
  w.px4Flag(false, 7.0);                           // resumed: the queued sample ran before the timer
  w.ran(7.01);
  EXPECT_TRUE(w.inForce());
  w.ran(7.4);                                      // short gap (< 0.6 s): PX4 can't have flagged it
  EXPECT_TRUE(w.inForce());
}

TEST(RegistrationWatchTest, UnconfirmedWatchKeepsTheOldBehaviour) {
  RegistrationWatch w("PATROL mode");               // drone_patrol: a stall is already a latched drop there
  w.registered(0.0);
  EXPECT_TRUE(w.inForce());
  w.ran(0.1);
  w.ran(4.0);
  EXPECT_TRUE(w.inForce());
}

TEST(RegistrationWatchTest, MissingFromValidRegistrationsMaskIsADrop) {
  RegistrationWatch w("DAA arming check");
  w.registered(0.0);
  w.maskSeen(false, 0.2);                 // a request PX4 sent before it handled the registration
  EXPECT_TRUE(w.inForce());
  w.maskSeen(true, 0.5);
  EXPECT_TRUE(w.inForce());
  w.maskSeen(false, 0.8);                 // PX4 removed it (externalChecks.cpp:305-316)
  EXPECT_TRUE(w.lost());
  EXPECT_EQ(w.problem(), "PX4 dropped the DAA arming check (no longer in its valid registrations)");
}

TEST(RegistrationWatchTest, NeverInValidRegistrationsMaskAfterTheGraceIsADrop) {
  RegistrationWatch w("DAA arming check");
  w.registered(0.0);
  w.maskSeen(false, 3.0);
  EXPECT_TRUE(w.inForce());
  w.maskSeen(false, 3.6);
  EXPECT_TRUE(w.lost());
}
