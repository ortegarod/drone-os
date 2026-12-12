// Landing-spot check: watcher trigger table, LZ_CHECK state machine, pad-relative heights, flight-area checks.
#include <gtest/gtest.h>

#include "drone_landing/lz_logic.hpp"

using namespace drone_landing;

namespace {

Site site(double floor = 25.0, double hill_ground = 0.0)
{
  Site s;
  s.valid = true;
  s.floor = floor;
  s.pads = {
    Pad{"home", "Home", true, NE{0, 0}, 0.0},
    Pad{"rally-1", "Spot 1", false, NE{60, 0}, 0.0},
    Pad{"rally-2", "Hill", false, NE{0, 80}, hill_ground},
  };
  s.area.valid = true;
  s.area.inclusion = {NE{-100, -100}, NE{150, -100}, NE{150, 150}, NE{-100, 150}};
  s.area.max_up = 80.0;
  return s;
}

VehicleSample rtlPause(double t, NE pos = {}, double up = 25.0, uint8_t nav = kNavAutoRtl)
{
  VehicleSample v;
  v.t = t;
  v.armed = true;
  v.nav_state = nav;
  v.pos_valid = true;
  v.pos = pos;
  v.up = up;
  v.vz = 0.05;
  return v;
}

struct Sim
{
  Site s = site();
  LzCheck check;
  std::map<std::string, Assessment> a;
  double t{100.0};
  NE pos{0.2, 0.1};
  double up{25.0};
  std::optional<double> heading;

  CheckInput in() const {return CheckInput{t, pos, up, &a, heading};}
  void see(const std::string & id, Occupied o, bool saw = true, std::vector<std::pair<std::string, double>> who = {})
  {
    a[id] = Assessment{o, who, saw, t};
  }
  // Fly to the current setpoint and run the mode for `secs` at 10 Hz, re-sending the assessments as fresh.
  Request fly(double secs, bool refresh = true)
  {
    Request last = Request::None;
    for (int k = 0; k < static_cast<int>(secs * 10); ++k) {
      t += 0.1;
      pos = check.setpoint().pos;
      up = check.setpoint().up;
      if (refresh) {for (auto & kv : a) {kv.second.received_t = t;}}
      const Request r = check.step(in());
      if (r != Request::None) {last = r;}
    }
    return last;
  }
};

}  // namespace

// ---- watcher trigger table --------------------------------------------------------------------------------------

TEST(Watcher, OperatorReturnPauseTriggersAfterSettling)
{
  Watcher w;
  const Site s = site();
  EXPECT_FALSE(w.update(rtlPause(0.0), s, 25.0));
  EXPECT_FALSE(w.update(rtlPause(0.5), s, 25.0));
  const auto pad = w.update(rtlPause(1.0), s, 25.0);
  ASSERT_TRUE(pad);
  EXPECT_EQ(s.pads[*pad].id, "home");
}

TEST(Watcher, LinkLossReturnTriggersAfterTheHoldNotDuringIt)
{
  Watcher w;
  const Site s = site();
  // COM_FAIL_ACT_T: 5 s of Hold (nav 4, failsafe set) before the Return. Over the pad at the pause height: no trigger.
  for (double t = 0.0; t <= 5.0; t += 0.1) {
    EXPECT_FALSE(w.update(rtlPause(t, {}, 25.0, kNavAutoLoiter), s, 25.0)) << t;
  }
  EXPECT_FALSE(w.update(rtlPause(5.1), s, 25.0));
  EXPECT_TRUE(w.update(rtlPause(6.2), s, 25.0));
}

TEST(Watcher, NeverOnHoldLandOrWhileMoving)
{
  const Site s = site();
  for (uint8_t nav : {kNavAutoLoiter, kNavAutoLand, uint8_t{2}, uint8_t{3}}) {
    Watcher w;
    for (double t = 0.0; t < 3.0; t += 0.1) {EXPECT_FALSE(w.update(rtlPause(t, {}, 25.0, nav), s, 25.0));}
  }
  Watcher w;
  for (double t = 0.0; t < 3.0; t += 0.1) {
    auto v = rtlPause(t);
    v.vz = 1.0;                                        // RTL descending to the pause height / landing
    EXPECT_FALSE(w.update(v, s, 25.0));
    EXPECT_FALSE(w.update(rtlPause(t, {20.0, 0.0}), s, 25.0));   // still on the way in
    EXPECT_FALSE(w.update(rtlPause(t, {}, 32.0), s, 25.0));      // above the descend band (cone return altitude)
  }
  auto landed = rtlPause(0.0);
  landed.in_air = false;
  EXPECT_FALSE(w.pauseOver(landed, s, 25.0));
  auto disarmed = rtlPause(0.0);
  disarmed.armed = false;
  EXPECT_FALSE(w.pauseOver(disarmed, s, 25.0));
  Site no_pads;
  EXPECT_FALSE(w.pauseOver(rtlPause(0.0), no_pads, 25.0));
}

TEST(Watcher, DescendBandIsAboveThePadsOwnGround)
{
  const Site s = site(25.0, 20.0);   // Hill pad 20 m above Home ground
  Watcher w;
  EXPECT_FALSE(w.pauseOver(rtlPause(0.0, {0, 80}, 25.0), s, 25.0));   // only 5 m above the hill
  const auto pad = w.pauseOver(rtlPause(0.0, {0, 80}, 45.0), s, 25.0);
  ASSERT_TRUE(pad);
  EXPECT_EQ(s.pads[*pad].id, "rally-2");
  // RTL_DESCEND_ALT unknown (companion probe down): any pause at least 2 m above the pad counts.
  EXPECT_TRUE(w.pauseOver(rtlPause(0.0, {}, 12.0), s, -1.0));
  EXPECT_FALSE(w.pauseOver(rtlPause(0.0, {}, 1.5), s, -1.0));
}

TEST(Watcher, RemembersWhereTheDroneCameFrom)
{
  Watcher w;
  const Site s = site();
  w.update(rtlPause(0.0, {-40.0, -5.0}, 30.0), s, 25.0);
  w.update(rtlPause(1.0, {-5.0, 0.0}, 30.0), s, 25.0);   // inside the Home cylinder: not an approach point
  ASSERT_TRUE(w.approachFrom());
  EXPECT_DOUBLE_EQ(w.approachFrom()->n, -40.0);
}

// ---- LZ_CHECK ----------------------------------------------------------------------------------------------------

TEST(LzCheck, ClearPadLookFromStandoffThenLandOverThePad)
{
  Sim m;
  m.see("home", Occupied::No, false);
  m.check.start(m.s, 0, m.in(), NE{-50.0, 0.0});
  ASSERT_EQ(m.check.phase(), Phase::Standoff);
  // 45 deg camera, 25 m up: standoff 25 m from the pad, on the approach side, facing the pad.
  EXPECT_NEAR(m.check.setpoint().pos.n, -25.0, 1e-6);
  EXPECT_NEAR(m.check.setpoint().pos.e, 0.0, 1e-6);
  EXPECT_NEAR(m.check.setpoint().up, 25.0, 1e-6);
  ASSERT_TRUE(m.check.setpoint().heading_rad);
  EXPECT_NEAR(*m.check.setpoint().heading_rad, 0.0, 1e-6);
  m.fly(0.1);
  EXPECT_EQ(m.check.phase(), Phase::Look);
  m.see("home", Occupied::No, true);
  m.fly(4.0);
  EXPECT_EQ(m.check.phase(), Phase::Look);           // the look lasts look_s
  m.fly(1.1);
  EXPECT_EQ(m.check.phase(), Phase::Return);
  EXPECT_NEAR(m.check.setpoint().pos.n, 0.0, 1e-6);
  const Request r = m.fly(0.2);
  EXPECT_EQ(r, Request::Land);
  EXPECT_EQ(m.check.phase(), Phase::Landing);
  EXPECT_EQ(m.check.outcome(), "clear");
  EXPECT_FALSE(m.check.alert());
  EXPECT_NE(m.check.message().find("clear after a 5 s look from 25 m"), std::string::npos);
  EXPECT_EQ(m.fly(1.05), Request::Land);             // PX4 not in Land yet: asked again
  m.check.deactivated(true);
  EXPECT_EQ(m.check.phase(), Phase::Idle);
  EXPECT_EQ(m.check.outcome(), "clear");
}

TEST(LzCheck, LandsOnlyOnceOverThePadNotAtTheEdgeOfTheArrivalRadius)
{
  // PX4 Land comes down where it starts: commanding it 2.4 m out (inside arrive_m) lands 2.4 m off the pad.
  Sim m;
  m.see("home", Occupied::No, false);
  m.check.start(m.s, 0, m.in(), NE{-50.0, 0.0});
  m.fly(0.1);
  m.see("home", Occupied::No, true);
  m.fly(5.1);
  ASSERT_EQ(m.check.phase(), Phase::Return);
  m.pos = NE{-2.4, 0.0};
  EXPECT_EQ(m.check.step(m.in()), Request::None);
  EXPECT_EQ(m.check.phase(), Phase::Return);
  m.pos = NE{-0.8, 0.0};
  EXPECT_EQ(m.check.step(m.in()), Request::Land);
  EXPECT_EQ(m.check.phase(), Phase::Landing);
}

TEST(LzCheck, OccupiedPadDivertsToTheNearestClearPad)
{
  Sim m;
  m.see("home", Occupied::Yes, true, {{"person", 4.2}});
  m.see("rally-1", Occupied::No, false);
  m.see("rally-2", Occupied::No, false);
  m.check.start(m.s, 0, m.in(), std::nullopt);
  ASSERT_EQ(m.check.phase(), Phase::Divert);
  EXPECT_EQ(m.check.pad()->id, "rally-1");
  EXPECT_EQ(m.check.outcome(), "occupied");
  EXPECT_TRUE(m.check.alert());
  EXPECT_EQ(m.check.occupants(), std::vector<std::string>{"person 4.2 m"});
  EXPECT_NE(m.check.message().find("landing spot Home occupied (person 4.2 m): diverting to Spot 1"),
    std::string::npos);
  m.fly(0.1);                                        // arrived at Spot 1: check it from its standoff
  EXPECT_EQ(m.check.phase(), Phase::Standoff);
  EXPECT_EQ(m.check.pad()->id, "rally-1");
  // approached from Home (south of it): standoff on that side
  EXPECT_NEAR(m.check.setpoint().pos.n, 35.0, 0.01);
  EXPECT_EQ(m.check.tried(), std::vector<std::string>{"home"});
  EXPECT_EQ(m.check.outcome(), "");                  // Spot 1 has no outcome yet
  EXPECT_FALSE(m.check.alert());
}

TEST(LzCheck, OccupantSeenDuringTheLookDiverts)
{
  Sim m;
  m.see("home", Occupied::No, true);
  m.see("rally-1", Occupied::No, false);
  m.check.start(m.s, 0, m.in(), std::nullopt);
  m.fly(2.0);
  ASSERT_EQ(m.check.phase(), Phase::Look);
  m.see("home", Occupied::Yes, true, {{"vehicle", 6.0}});
  m.fly(0.1);
  EXPECT_EQ(m.check.phase(), Phase::Divert);
  EXPECT_EQ(m.check.pad()->id, "rally-1");
}

TEST(LzCheck, AllPadsOccupiedHoldsOverTheLastPadAndAlerts)
{
  Sim m;
  for (const char * id : {"home", "rally-1", "rally-2"}) {m.see(id, Occupied::Yes, true, {{"person", 1.0}});}
  m.check.start(m.s, 0, m.in(), std::nullopt);
  EXPECT_EQ(m.check.phase(), Phase::Holding);
  EXPECT_EQ(m.check.pad()->id, "home");
  EXPECT_TRUE(m.check.alert());
  EXPECT_NE(m.check.message().find("no clear landing spot left, holding above it"), std::string::npos);
  EXPECT_EQ(m.check.setpoint().up, 25.0);
  EXPECT_EQ(m.fly(30.0), Request::None);             // holds: never lands on an occupied pad by itself
  EXPECT_EQ(m.check.phase(), Phase::Holding);
}

TEST(LzCheck, DivertChainTriesEveryPadOnceThenHolds)
{
  Sim m;
  m.see("home", Occupied::Yes, true, {{"person", 1.0}});
  m.see("rally-1", Occupied::No, false);
  m.see("rally-2", Occupied::No, false);
  m.check.start(m.s, 0, m.in(), std::nullopt);
  ASSERT_EQ(m.check.pad()->id, "rally-1");
  m.see("rally-1", Occupied::Yes, true, {{"person", 2.0}});
  m.fly(0.1);
  ASSERT_EQ(m.check.phase(), Phase::Divert);
  EXPECT_EQ(m.check.pad()->id, "rally-2");
  m.see("rally-2", Occupied::Yes, true, {{"vehicle", 3.0}});
  m.fly(0.1);
  EXPECT_EQ(m.check.phase(), Phase::Holding);
  EXPECT_EQ(m.check.tried().size(), 3u);
}

TEST(LzCheck, UnknownAssessmentLandsNotChecked)
{
  Sim m;                                             // no assessment at all: detector dead
  m.check.start(m.s, 0, m.in(), std::nullopt);
  EXPECT_EQ(m.check.phase(), Phase::Landing);
  EXPECT_EQ(m.check.outcome(), "not_checked");
  EXPECT_TRUE(m.check.alert());
  EXPECT_NE(m.check.message().find("NOT checked: no camera detections"), std::string::npos);
  EXPECT_EQ(m.check.step(m.in()), Request::Land);

  Sim stale;                                         // the last assessment is 4 s old
  stale.see("home", Occupied::No, true);
  stale.a["home"].received_t = stale.t - 4.0;
  stale.check.start(stale.s, 0, stale.in(), std::nullopt);
  EXPECT_EQ(stale.check.phase(), Phase::Landing);
  EXPECT_EQ(stale.check.outcome(), "not_checked");
}

TEST(LzCheck, LookTimeoutWithoutSeeingThePadLandsNotChecked)
{
  Sim m;
  m.see("home", Occupied::No, false);                // detector alive, pad never in the camera view
  m.check.start(m.s, 0, m.in(), std::nullopt);
  m.fly(0.1);
  ASSERT_EQ(m.check.phase(), Phase::Look);
  m.fly(5.1);
  ASSERT_EQ(m.check.phase(), Phase::Return);
  EXPECT_EQ(m.fly(0.2), Request::Land);
  EXPECT_EQ(m.check.outcome(), "not_checked");
  EXPECT_NE(m.check.message().find("never entered the camera view"), std::string::npos);

  Sim dead;                                          // detector dies during the look
  dead.see("home", Occupied::No, false);
  dead.check.start(dead.s, 0, dead.in(), std::nullopt);
  dead.fly(0.1);
  dead.fly(5.1, false);
  EXPECT_EQ(dead.fly(0.2, false), Request::Land);
  EXPECT_NE(dead.check.message().find("no camera detections"), std::string::npos);
}

TEST(LzCheck, HeightsAreRelativeToEachPadsGround)
{
  // Hill pad 20 m above Home ground, floor 25: from Home at 25 m, fly over at >= 45 m and look from >= 25 m above
  // the hill, never 5 m above it (Home-relative heights).
  Sim m;
  m.s = site(25.0, 20.0);
  m.s.pads.erase(m.s.pads.begin() + 1);              // Home and Hill only
  m.see("home", Occupied::Yes, true, {{"person", 1.0}});
  m.see("rally-2", Occupied::No, false);
  m.check.start(m.s, 0, m.in(), std::nullopt);
  ASSERT_EQ(m.check.phase(), Phase::Divert);
  EXPECT_NEAR(m.check.setpoint().up, 45.0, 1e-6);
  EXPECT_NE(m.check.message().find("at 25 m above its ground"), std::string::npos);
  m.fly(0.1);
  ASSERT_EQ(m.check.phase(), Phase::Standoff);
  EXPECT_NEAR(m.check.setpoint().up, 45.0, 1e-6);
  m.fly(0.1);
  ASSERT_EQ(m.check.phase(), Phase::Look);
  EXPECT_NEAR(m.check.lookHeight(), 25.0, 1e-6);
  EXPECT_GE(m.check.lookHeight(), m.s.floor);
}

TEST(LzCheck, LookHeightIsTheHigherOfFloorAndCurrent)
{
  Sim m;
  m.up = 31.0;                                       // paused higher than the floor: keep it, never descend
  m.see("home", Occupied::No, false);
  m.check.start(m.s, 0, m.in(), std::nullopt);
  EXPECT_NEAR(m.check.setpoint().up, 31.0, 1e-6);
  Sim low;
  low.up = 12.0;                                     // below the floor: climb to it for the look
  low.see("home", Occupied::No, false);
  low.check.start(low.s, 0, low.in(), std::nullopt);
  EXPECT_NEAR(low.check.setpoint().up, 25.0, 1e-6);
}

TEST(LzCheck, StandoffAvoidsNoFlyAreasAndLandsNotCheckedWhenNoneFits)
{
  Sim m;
  m.s.area.exclusions = {{NE{-40, -10}, NE{-10, -10}, NE{-10, 10}, NE{-40, 10}}};   // south of Home
  m.see("home", Occupied::No, false);
  m.check.start(m.s, 0, m.in(), NE{-50.0, 0.0});
  ASSERT_EQ(m.check.phase(), Phase::Standoff);
  const NE sp = m.check.setpoint().pos;
  EXPECT_FALSE(insidePolygon(sp, m.s.area.exclusions[0]));
  EXPECT_NEAR(dist(sp, NE{}), 25.0, 1e-6);

  Sim tight;                                         // flight area only 20 m around Home: no 25 m standoff fits
  tight.s.area.inclusion = {NE{-20, -20}, NE{20, -20}, NE{20, 20}, NE{-20, 20}};
  tight.see("home", Occupied::No, false);
  tight.check.start(tight.s, 0, tight.in(), std::nullopt);
  EXPECT_EQ(tight.check.phase(), Phase::Landing);
  EXPECT_EQ(tight.check.outcome(), "not_checked");
  EXPECT_NE(tight.check.message().find("no standoff point inside the flight area"), std::string::npos);
}

TEST(LzCheck, DivertSkipsPadsOutsideTheFlightAreaOrAboveTheCeiling)
{
  Sim m;
  m.s.area.max_up = 40.0;                            // Hill at 20 m ground needs 45 m
  m.s.pads[2].ground = 20.0;
  m.s.area.exclusions = {{NE{40, -10}, NE{50, -10}, NE{50, 10}, NE{40, 10}}};       // between Home and Spot 1
  m.see("home", Occupied::Yes, true, {{"person", 1.0}});
  m.see("rally-1", Occupied::No, false);
  m.see("rally-2", Occupied::No, false);
  m.check.start(m.s, 0, m.in(), std::nullopt);
  EXPECT_EQ(m.check.phase(), Phase::Holding);
}

TEST(LzCheck, PilotOverrides)
{
  Sim m;
  std::string why;
  EXPECT_FALSE(m.check.landNow(m.in(), why));
  EXPECT_EQ(why, "no landing check running");
  for (const char * id : {"home", "rally-1", "rally-2"}) {m.see(id, Occupied::Yes, true, {{"person", 1.0}});}
  m.check.start(m.s, 0, m.in(), std::nullopt);
  ASSERT_EQ(m.check.phase(), Phase::Holding);
  EXPECT_FALSE(m.check.divertTo("nowhere", m.in(), why));
  EXPECT_TRUE(m.check.divertTo("rally-2", m.in(), why));
  EXPECT_EQ(m.check.phase(), Phase::Divert);
  EXPECT_EQ(m.check.pad()->id, "rally-2");
  EXPECT_TRUE(m.check.landNow(m.in(), why));
  EXPECT_EQ(m.check.phase(), Phase::Landing);
  EXPECT_EQ(m.check.outcome(), "forced");
  EXPECT_EQ(m.check.step(m.in()), Request::Land);
  m.check.deactivated(true);

  Sim c;
  c.see("home", Occupied::No, false);
  c.check.start(c.s, 0, c.in(), std::nullopt);
  EXPECT_TRUE(c.check.cancel(why));
  EXPECT_EQ(c.check.phase(), Phase::Idle);
  EXPECT_EQ(c.check.outcome(), "cancelled");
  EXPECT_EQ(c.check.step(c.in()), Request::Hold);
  EXPECT_FALSE(c.check.cancel(why));
}

TEST(LzCheck, TakenOverByThePilotOrPx4StandsDown)
{
  Sim m;
  m.see("home", Occupied::No, false);
  m.check.start(m.s, 0, m.in(), std::nullopt);
  const uint32_t seq = m.check.eventSeq();
  m.check.deactivated(false);                        // e.g. critical battery Land, or a pilot mode switch
  EXPECT_EQ(m.check.phase(), Phase::Idle);
  EXPECT_EQ(m.check.outcome(), "stood_down");
  EXPECT_GT(m.check.eventSeq(), seq);
}

TEST(FlightArea, PointsLegsMarginAndCeiling)
{
  FlightArea a;
  a.valid = true;
  a.inclusion = {NE{0, 0}, NE{100, 0}, NE{100, 100}, NE{0, 100}};
  a.exclusions = {{NE{40, 40}, NE{60, 40}, NE{60, 60}, NE{40, 60}}};
  a.max_up = 50.0;
  EXPECT_TRUE(fenceAllows(a, NE{10, 10}, NE{20, 20}, 30.0));
  EXPECT_FALSE(fenceAllows(a, NE{10, 10}, NE{20, 20}, 51.0));      // above the ceiling
  EXPECT_FALSE(fenceAllows(a, NE{10, 10}, NE{98, 50}, 30.0));      // within 3 m of the edge
  EXPECT_FALSE(fenceAllows(a, NE{10, 10}, NE{120, 50}, 30.0));     // outside
  EXPECT_FALSE(fenceAllows(a, NE{30, 50}, NE{70, 50}, 30.0));      // leg crosses the no-fly area
  EXPECT_FALSE(fenceAllows(a, NE{10, 10}, NE{38.5, 50}, 30.0));    // too close to the no-fly area
  FlightArea none;
  EXPECT_TRUE(fenceAllows(none, NE{}, NE{500, 500}, 500.0));
}

// ---- facing the pad -----------------------------------------------------------------------------------------------

namespace {

// PX4 v1.15.4 GotoControl heading smoothing, reduced to what matters here: it moves its heading toward
// heading + wrap_pi(target - heading) clamped to [-pi, pi] (VelocitySmoothing max "velocity" pi), at most
// max_step per update, and stores it wrapped to [-pi, pi) (HeadingSmoothing.cpp:48-58).
struct Px4Heading
{
  double h;
  void step(double target, double max_step = 0.0785)
  {
    const double goal = std::clamp(h + wrapPi(target - h), -kPi, kPi);
    h = wrapPi(h + std::clamp(goal - h, -max_step, max_step));
  }
};

}  // namespace

TEST(Facing, Px4CannotTurnFromSouthToTheEastHalfDirectly)
{
  // SITL: after looking south at Home, PX4 held -180 deg while R1's standoff asked for 0 deg (camera away from R1).
  Px4Heading px4{-kPi};
  for (int k = 0; k < 500; ++k) {px4.step(0.1);}
  EXPECT_NEAR(std::fabs(px4.h), kPi, 1e-9);
}

TEST(Facing, ReachableHeadingGetsThereFromAnyStart)
{
  for (double start = -180.0; start < 180.0; start += 7.5) {
    for (double goal = -180.0; goal <= 180.0; goal += 7.5) {
      Px4Heading px4{wrapPi(start * kPi / 180.0)};
      const double target = goal * kPi / 180.0;
      for (int k = 0; k < 500; ++k) {
        // the vehicle reports +pi where PX4 holds -pi: the worst case for the helper
        const double reported = px4.h <= -kPi + 1e-12 ? kPi : px4.h;
        px4.step(px4ReachableHeading(reported, target));
      }
      EXPECT_LE(angleDiffDeg(px4.h * 180.0 / kPi, goal), 3.5) << "from " << start << " to " << goal;
    }
  }
}

TEST(Facing, ReachableHeadingLeavesOrdinaryTurnsAlone)
{
  EXPECT_DOUBLE_EQ(px4ReachableHeading(1.5, 0.0), 0.0);
  EXPECT_DOUBLE_EQ(px4ReachableHeading(-1.5, 1.0), 1.0);
  EXPECT_DOUBLE_EQ(px4ReachableHeading(1.48, kPi), -kPi);            // to south from the east: fine
  EXPECT_DOUBLE_EQ(px4ReachableHeading(NAN, 0.3), 0.3);               // heading unknown: as asked
  EXPECT_NEAR(px4ReachableHeading(kPi, 0.1), -kPi / 2.0, 1e-12);      // from south to the north-east: via west
  EXPECT_NEAR(px4ReachableHeading(-kPi, 0.1), -kPi / 2.0, 1e-12);
}

TEST(LzCheck, LookStartsOnlyOnceTheDroneFacesThePad)
{
  Sim m;
  m.see("rally-1", Occupied::No, true);
  m.heading = kPi;                                   // arrived facing away (the SITL R1 look)
  m.check.start(m.s, 1, m.in(), NE{0.0, 0.0});
  ASSERT_EQ(m.check.phase(), Phase::Standoff);
  ASSERT_TRUE(m.check.setpoint().heading_rad);
  EXPECT_NEAR(*m.check.setpoint().heading_rad, 0.0, 1e-6);   // standoff south of the pad, facing north
  m.fly(3.0);
  EXPECT_EQ(m.check.phase(), Phase::Standoff);       // at the standoff, but the camera can't see the pad yet
  m.heading = 20.0 * kPi / 180.0;
  m.fly(0.1);
  EXPECT_EQ(m.check.phase(), Phase::Standoff);
  m.heading = 10.0 * kPi / 180.0;
  m.fly(0.1);
  EXPECT_EQ(m.check.phase(), Phase::Look);
  m.fly(5.1);
  EXPECT_EQ(m.check.outcome(), "clear");

  Sim stuck;                                         // never turns: not checked, and the reason says why
  stuck.see("rally-1", Occupied::No, true);
  stuck.heading = kPi;
  stuck.check.start(stuck.s, 1, stuck.in(), NE{0.0, 0.0});
  for (int k = 0; k < 120 && stuck.check.phase() == Phase::Standoff; ++k) {stuck.fly(1.0);}
  ASSERT_EQ(stuck.check.phase(), Phase::Return);
  stuck.fly(30.0);
  EXPECT_EQ(stuck.check.outcome(), "not_checked");
  EXPECT_NE(stuck.check.message().find("did not turn to face the landing spot"), std::string::npos);
}
