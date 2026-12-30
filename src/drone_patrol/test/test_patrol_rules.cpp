#include <gtest/gtest.h>

#include <cmath>

#include "drone_patrol/patrol_rules.hpp"

using drone_patrol::can_activate_patrol;
using drone_patrol::flown_speed;
using drone_patrol::leg_timeout_s;
using drone_patrol::should_take_off;

TEST(PatrolRulesTest, CanActivatePatrolRequiresValidUnfinishedUnfailedUnfailsafedPlan) {
  EXPECT_TRUE(can_activate_patrol(
      /*plan_valid=*/true, /*finished=*/false, /*failed=*/false, /*deactivated_by_failsafe=*/false));
  EXPECT_FALSE(can_activate_patrol(false, false, false, false));   // no plan loaded
  EXPECT_FALSE(can_activate_patrol(true, true, false, false));     // already finished
  EXPECT_FALSE(can_activate_patrol(true, false, true, false));     // already failed
  EXPECT_FALSE(can_activate_patrol(true, false, false, true));     // latched PX4 failsafe on current plan
  EXPECT_FALSE(can_activate_patrol(true, true, true, true));
}

TEST(PatrolRulesTest, TakeoffFromFreshLandDetector) {
  EXPECT_TRUE(should_take_off(0.5, /*in_air=*/false, NAN));      // landed per PX4, whatever the hint says
  EXPECT_FALSE(should_take_off(0.5, /*in_air=*/true, 512.0f));   // in the air: never take off again
  EXPECT_FALSE(should_take_off(3.0, /*in_air=*/true, 512.0f));
}

TEST(PatrolRulesTest, StaleOrMissingLandDetectorUsesDroneCoreHint) {
  EXPECT_TRUE(should_take_off(-1.0, true, 512.0f));    // never received
  EXPECT_FALSE(should_take_off(-1.0, false, NAN));
  EXPECT_TRUE(should_take_off(3.5, true, 512.0f));     // stale
  EXPECT_FALSE(should_take_off(3.5, false, NAN));
}

TEST(PatrolRulesTest, LegTimeoutUsesPx4CruiseWithoutCap) {
  // 3000 m requested at 10 m/s, PX4 MPC_XY_CRUISE 5 m/s: (3000 / 5 + 10) * 2 = 1220 s
  EXPECT_GE(leg_timeout_s(3000.0, flown_speed(10.0f, 5.0f), 2.0f), 1220.0);
  EXPECT_DOUBLE_EQ(leg_timeout_s(3000.0, flown_speed(10.0f, 5.0f), 2.0f), 1220.0);
  // short leg: at least 5 s base
  EXPECT_DOUBLE_EQ(leg_timeout_s(0.0, 5.0f, 2.0f), 20.0);
  EXPECT_DOUBLE_EQ(leg_timeout_s(1.0, 100.0f, 1.0f), 10.01);
}

TEST(PatrolRulesTest, FlownSpeedFallsBackToRequestedSpeed) {
  EXPECT_FLOAT_EQ(flown_speed(8.0f, 5.0f), 5.0f);
  EXPECT_FLOAT_EQ(flown_speed(8.0f, 0.0f), 8.0f);   // MPC_XY_CRUISE not reported / older drone_core
  EXPECT_FLOAT_EQ(flown_speed(0.0f, 0.0f), 5.0f);
  EXPECT_DOUBLE_EQ(leg_timeout_s(1000.0, 0.0f, 0.0f), (1000.0 / 5.0 + 10.0) * 2.0);
}

TEST(PatrolRulesTest, ExtractNavTraffAvoidFromCapabilitiesJson) {
  int val = -99;
  EXPECT_TRUE(drone_patrol::extract_nav_traff_avoid(
      R"({"drone":"drone1","px4_params":{"NAV_DLL_ACT":2,"NAV_TRAFF_AVOID":1,"SENS_BARO_QNH":1013.25}})", val));
  EXPECT_EQ(val, 1);

  EXPECT_TRUE(drone_patrol::extract_nav_traff_avoid(
      R"({"px4_params":{"NAV_TRAFF_AVOID":2}})", val));
  EXPECT_EQ(val, 2);

  EXPECT_FALSE(drone_patrol::extract_nav_traff_avoid(R"({"px4_params":null})", val));
  EXPECT_FALSE(drone_patrol::extract_nav_traff_avoid(R"({"px4_params":{"NAV_DLL_ACT":2}})", val));
}

TEST(PatrolRulesTest, DaaArmingFailureBlocksTwoAuthoritiesAndBvlosUnhealthyFeed) {
  using drone_patrol::daa_arming_failure;

  // Two traffic authorities (NAV_TRAFF_AVOID >= 2) always blocks arming, even outside BVLOS mode.
  EXPECT_NE(daa_arming_failure(false, true, 2, 0.2, true, "").find("two traffic authorities"), std::string::npos);

  // Non-BVLOS with NAV_TRAFF_AVOID == 1 allows arming even if traffic feed is offline.
  EXPECT_EQ(daa_arming_failure(false, true, 1, -1.0, false, "no traffic feed received"), "");

  // BVLOS mode requires NAV_TRAFF_AVOID == 1 and fresh, healthy TrafficStatus.
  EXPECT_NE(daa_arming_failure(true, true, 0, 0.2, true, "").find("NAV_TRAFF_AVOID=0"), std::string::npos);
  EXPECT_EQ(daa_arming_failure(true, true, 1, -1.0, false, ""), "DAA: traffic status missing");
  EXPECT_EQ(daa_arming_failure(true, true, 1, 1.8, true, ""), "DAA: traffic status stale");
  EXPECT_EQ(daa_arming_failure(true, true, 1, 0.3, false, "traffic feed 7.2 s old"), "DAA: traffic feed 7.2 s old");
  EXPECT_EQ(daa_arming_failure(true, true, 1, 0.3, true, ""), "");
}

TEST(PatrolRulesTest, ClassifyFinalReturnDistinguishesSuccessHandoverFailsafeAndRefusal) {
  using drone_patrol::classify_final_return;
  using drone_patrol::FinalReturnOutcome;
  EXPECT_EQ(classify_final_return(/*success=*/true, /*deactivated=*/false, /*failsafe=*/false),
            FinalReturnOutcome::WaitDisarm);
  EXPECT_EQ(classify_final_return(false, true, false), FinalReturnOutcome::HandedOver);   // LZ_CHECK / pilot took over
  EXPECT_EQ(classify_final_return(false, true, true), FinalReturnOutcome::Failsafe);      // PX4 failsafe during Return
  EXPECT_EQ(classify_final_return(false, false, false), FinalReturnOutcome::Failed);      // PX4 refused / aborted Return
}
