// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>
#include "../src/tracking_critics.cpp"
#include "../src/guarded_acceleration.hpp"

TEST(GuardedAcceleration, RestartAfterProtectiveStopPreservesTheNewDirection)
{
  using namespace std::chrono_literals;
  using Ramp = ranger_nav_plugins::GuardedAcceleration;
  Ramp ramp(.30,.10);
  const auto t = Ramp::Clock::time_point{} + 10s;
  Ramp::Command request, stop;
  request.linear.x = -.191; request.linear.y = -.038;
  ramp.observe(stop,t);
  ramp.limit(request,t+100ms);
  EXPECT_NEAR(std::hypot(request.linear.x,request.linear.y),.03,1e-8);
  EXPECT_NEAR(request.linear.y/request.linear.x,.038/.191,1e-8);
  ramp.observe(request,t+101ms);
  request.linear.x = .2; request.linear.y = 0.; request.angular.z = .1;
  ramp.limit(request,t+150ms);
  EXPECT_NEAR(request.linear.x,.045,1e-8);
  EXPECT_NEAR(request.angular.z,.0225,1e-8);
  ramp.limit(stop,t+151ms);
  EXPECT_EQ(stop.linear.x,0.); EXPECT_EQ(stop.angular.z,0.);
}

TEST(GuardedAcceleration, StaleFeedbackCannotAuthorizeCruiseOrDelayBraking)
{
  using namespace std::chrono_literals;
  using Ramp = ranger_nav_plugins::GuardedAcceleration;
  Ramp ramp(.30,.10);
  const auto t = Ramp::Clock::time_point{} + 10s;
  Ramp::Command v;
  v.linear.x = .2;
  ramp.limit(v,t);
  EXPECT_NEAR(v.linear.x,.03,1e-8);
  v.linear.x = .2;
  ramp.observe(v,t+10ms);
  v.linear.x = .01;
  ramp.limit(v,t+100ms);
  EXPECT_EQ(v.linear.x,.01);
  v.linear.x = .2;
  ramp.limit(v,t+500ms);
  EXPECT_NEAR(v.linear.x,.03,1e-8);
  v.linear.x = 0.; v.angular.z = -.1;
  ramp.limit(v,t+600ms);
  EXPECT_EQ(v.angular.z,-.1);
}

TEST(DriveContinuity, RejectsOnlyFloatingPointResidue)
{
  using namespace ranger_nav_plugins;
  EXPECT_FALSE(std::signbit(cleanAxis(-3.469446951953614e-18)));
  EXPECT_EQ(cleanAxis(3.469446951953614e-18), 0.);
  EXPECT_EQ(cleanAxis(-1e-7), -1e-7);
  EXPECT_TRUE(std::isnan(cleanAxis(NAN)));
  EXPECT_EQ(driveBranch(.2, -3.47e-18, .00875), DriveBranch::steer);
  EXPECT_EQ(driveBranch(0, 0, -.2), DriveBranch::pivot);
  EXPECT_EQ(driveBranch(0, -.05, 0), DriveBranch::parallel);
}

TEST(DriveContinuity, PrefersContinuousTranslationWithoutForcingIt)
{
  class HardwareCritic : public ranger_nav_plugins::SteeringContinuityCritic {
  public:
    HardwareCritic() {drive_change_cost_ = 2.;}
  } critic;
  dwb_msgs::msg::Trajectory2D parallel, arc, straight, stop;
  parallel.velocity.x = .199; parallel.velocity.y = .0176;
  straight.velocity.x = .2;
  arc.velocity.x = .2; arc.velocity.theta = .00875;
  critic.debrief(parallel.velocity);
  EXPECT_LT(critic.scoreTrajectory(parallel), .01);
  EXPECT_GT(critic.scoreTrajectory(arc), 2.);
  EXPECT_GT(critic.scoreTrajectory(straight), 2.);
  EXPECT_DOUBLE_EQ(critic.scoreTrajectory(stop), 0.);
  critic.debrief(stop.velocity);
  EXPECT_LT(critic.scoreTrajectory(arc), .2);
  critic.reset();
  EXPECT_DOUBLE_EQ(critic.scoreTrajectory(arc), 0.);
  parallel.velocity.x = .0002; parallel.velocity.y = -.12;
  critic.debrief(parallel.velocity);
  parallel.velocity.x = -.0004;
  EXPECT_GT(critic.scoreTrajectory(parallel), 2.);
  EXPECT_TRUE(std::isfinite(critic.scoreTrajectory(parallel)));
}

TEST(DriveContinuity, SpeedPreferenceNeverDelaysAStopOrRewardsModeSwitches)
{
  class HardwareCritic : public ranger_nav_plugins::SteeringContinuityCritic {
  public:
    HardwareCritic() {speed_change_cost_ = 80.;}
  } critic;
  dwb_msgs::msg::Trajectory2D t;
  t.velocity.x = .18;
  critic.debrief(t.velocity);
  EXPECT_NEAR(critic.scoreTrajectory(t), 0., 1e-10);
  t.velocity.x = .08;
  EXPECT_NEAR(critic.scoreTrajectory(t), .8, 1e-10);
  t.velocity.y = .001;
  EXPECT_GT(critic.scoreTrajectory(t), .8);
  t.velocity = nav_2d_msgs::msg::Twist2D{};
  EXPECT_DOUBLE_EQ(critic.scoreTrajectory(t), 0.);
  critic.debrief(t.velocity);
  t.velocity.x = .15;
  EXPECT_NEAR(critic.scoreTrajectory(t), 0., 1e-10);
}

TEST(PathTracking, ScoresCornerCuttingEvenWhenBothEndpointsAreOnPath)
{
  ranger_nav_plugins::PathTrackingCritic critic;
  nav_2d_msgs::msg::Path2D path;
  geometry_msgs::msg::Pose2D p;
  p.x = 0; p.y = 0; path.poses.push_back(p);
  p.x = 1; path.poses.push_back(p);
  p.y = 1; path.poses.push_back(p);
  geometry_msgs::msg::Pose2D zero_pose;
  nav_2d_msgs::msg::Twist2D zero_velocity;
  ASSERT_TRUE(critic.prepare(zero_pose, zero_velocity, zero_pose, path));
  dwb_msgs::msg::Trajectory2D following; following.poses = path.poses;
  EXPECT_DOUBLE_EQ(critic.scoreTrajectory(following), 0.0);
  auto shortcut = following; shortcut.poses[1].x = shortcut.poses[1].y = 0.5;
  EXPECT_NEAR(critic.scoreTrajectory(shortcut), 1.0 / 6.0, 1e-9);
  auto dense = shortcut;
  for (auto q : shortcut.poses) {dense.poses.push_back(q);}
  EXPECT_DOUBLE_EQ(critic.scoreTrajectory(shortcut), critic.scoreTrajectory(dense));
  for (auto & q : following.poses) {q.theta = M_PI_2;}
  EXPECT_GT(critic.scoreTrajectory(following), 0.0);
  // A lateral reference may explicitly retain a sideways chassis heading.
  for (auto & q : path.poses) {q.theta = M_PI_2;}
  ASSERT_TRUE(critic.prepare(zero_pose, zero_velocity, zero_pose, path));
  EXPECT_DOUBLE_EQ(critic.scoreTrajectory(following), 0.0);
}
TEST(SteeringContinuity, InitialAlignmentAndReverseLateralTravelRemainPossible)
{
  ranger_nav_plugins::SteeringContinuityCritic critic;
  dwb_msgs::msg::Trajectory2D t; t.velocity.y = 0.1;
  EXPECT_DOUBLE_EQ(critic.scoreTrajectory(t), 0.0);
  nav_2d_msgs::msg::Twist2D v; v.x = 0.1; critic.debrief(v);
  EXPECT_NEAR(critic.scoreTrajectory(t), M_PI_2, 1e-9);
  critic.debrief(t.velocity);
  t.velocity.y = -0.1;
  EXPECT_DOUBLE_EQ(critic.scoreTrajectory(t), 0.0);
  nav_2d_msgs::msg::Twist2D stopped;
  critic.debrief(stopped);
  t.velocity.x = 0.1; t.velocity.y = 0.0;
  EXPECT_NEAR(critic.scoreTrajectory(t), M_PI_2, 1e-9);
  critic.reset();
  EXPECT_DOUBLE_EQ(critic.scoreTrajectory(t), 0.0);
}

TEST(SteeringContinuity, SidewaysCorrectionsStayOnTheSameLegalBranch)
{
  ranger_nav_plugins::SteeringContinuityCritic critic;
  dwb_msgs::msg::Trajectory2D t;
  t.velocity.x = .0002135; t.velocity.y = -.0602226;
  critic.debrief(t.velocity);
  t.velocity.x = -.0003847; t.velocity.y = -.1199994;
  EXPECT_NEAR(critic.scoreTrajectory(t), .00675, .0001);
  critic.debrief(t.velocity);
  // Continuing beyond the physical stop requires the other branch.
  t.velocity.x = std::cos(-2.2); t.velocity.y = std::sin(-2.2);
  EXPECT_GT(critic.scoreTrajectory(t), 2.5);
}
