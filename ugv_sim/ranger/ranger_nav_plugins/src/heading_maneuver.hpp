// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <optional>
#include "navigation_geometry.hpp"
namespace ranger_nav_plugins
{
// A committed, fully swept rotation: never translate while changing the chassis
// heading. Evaluate the complete turn, including intermediate corner clearance.
class HeadingManeuver
{
public:
  enum class Outcome {idle, braking, rotating, completed, timed_out, blocked};
  void reset() {active_=false;cooldown_=0;outcome_=Outcome::idle;blocked_.reset();}
  Outcome outcome() const {return outcome_;}
  // Give ordinary tracking a chance during the two-second turn cooldown.
  // Never reuse a blocked direction after progress, a map change or a pause.
  bool persistentBlock(const Pose2 & robot,double now,nav2_costmap_2d::Costmap2D & map,
    const nav2_costmap_2d::Footprint & footprint)
  {
    if(!blocked_) {return false;}
    if(now<cooldown_-2. || now>=cooldown_ || distance(*blocked_,robot)>=.025 ||
      std::abs(wrap(blocked_->a-robot.a))>=.08 || rotationFree(robot,heading_,map,footprint)) {
      blocked_.reset();
      return false;
    }
    if(now<cooldown_-1.) {return false;}
    blocked_.reset();
    return true;
  }
  bool active() const {return active_;}
  double target() const {return heading_;}
  std::optional<geometry_msgs::msg::Twist> compute(
    const Pose2 & robot,const geometry_msgs::msg::Twist & speed,
    const std::vector<Pose2> & path,const Projection & projection,
    nav2_costmap_2d::Costmap2D & map,const nav2_costmap_2d::Footprint & footprint,
    double now,double speed_scale,bool difficult,bool final_alignment=false)
  {
    outcome_=Outcome::idle;
    if(active_ && (std::abs(wrap(heading_-robot.a))<.06 || now>deadline_)) {
      outcome_=std::abs(wrap(heading_-robot.a))<.06?Outcome::completed:Outcome::timed_out;
      active_=false;cooldown_=now+2;return geometry_msgs::msg::Twist{};
    }
    // Mandatory path pivots are not optional heading changes. A previous
    // alignment's cooldown must not masquerade as a blocked rotation.
    if(!active_ && (now>=cooldown_ || final_alignment)) {
      // Look beyond the bend so alignment can finish while there is still
      // room to turn, before entering a passage too narrow for a pivot.
      const auto target=final_alignment?path.back():lookahead(path,projection,2.0,true);
      const double desired=target.a;
      const double current=freeDistance(path,projection,robot.a,map,footprint);
      // The far preview may already be turning out of a doorway. Don't
      // swing the chassis across it while the nearer plan is better aligned
      // with our current heading. A blocked passage still uses the sweep below.
      const double near=lookahead(path,projection,1.,true).a;
      const bool aligned=std::abs(wrap(desired-near))<=std::abs(wrap(robot.a-near))+.06;
      const double correction=std::abs(wrap(desired-robot.a));
      // On a shallow bend, wait until the checked path at the chassis
      // actually favors the new yaw. Leave room to anticipate major turns.
      const bool early=correction<.55 && current>=.6 &&
        std::abs(wrap(desired-projection.pose.a))>std::abs(wrap(robot.a-projection.pose.a))+.06;
      if((final_alignment || (aligned && !early)) && correction>(final_alignment?.06:.30) &&
        rotationFree(robot,desired,map,footprint) &&
        (final_alignment || freeDistance(path,projection,desired,map,footprint)+.05>=current)) {
        begin(desired,robot.a,now,speed_scale);
      } else if(difficult || (!final_alignment && current<.6)) {
        // A still-moving controller must be able to turn before it enters
        // a passage where its current heading will block the footprint.
        const double tangent=std::atan2(target.y-robot.y,target.x-robot.x);
        double best=current+.20,chosen=robot.a;
        // A small correction can clear the same gap as a half-turn. The
        // front lidar should face along the path when both headings fit.
        constexpr double min_correction=.10;
        for(double candidate:{desired,tangent,wrap(robot.a+M_PI_2),wrap(robot.a-M_PI_2),wrap(tangent+M_PI)}) {
          const double turn=std::abs(wrap(candidate-robot.a));
          if(turn<min_correction || !rotationFree(robot,candidate,map,footprint)) {continue;}
          const double free=freeDistance(path,projection,candidate,map,footprint);
          const double rear=std::max(0.,-std::cos(candidate-tangent));
          const double score=free-.02*turn-.10*rear;
          if(free>=.3 && score>best) {best=score;chosen=candidate;}
        }
        if(std::abs(wrap(chosen-robot.a))>=min_correction) {begin(chosen,robot.a,now,speed_scale);}
      }
    }
    if(!active_) {return std::nullopt;}
    geometry_msgs::msg::Twist command;
    // Stop safely if a new obstacle enters the swept rotation area.
    if(!rotationFree(robot,heading_,map,footprint)) {
      outcome_=Outcome::blocked;
      if(!final_alignment) {blocked_=robot;}
      active_=false;cooldown_=now+2;return command;
    }
    if(std::hypot(speed.linear.x,speed.linear.y)>.025) {outcome_=Outcome::braking;return command;}
    outcome_=Outcome::rotating;
    const double bound=.25*speed_scale;
    const double target=std::clamp(1.3*wrap(heading_-robot.a),-bound,bound);
    command.angular.z=std::clamp(target,speed.angular.z-.05,speed.angular.z+.05);
    command.angular.z=std::clamp(command.angular.z,-bound,bound);
    return command;
  }
private:
  static double freeDistance(const std::vector<Pose2> & path,const Projection & p,double heading,
    nav2_costmap_2d::Costmap2D & map,const nav2_costmap_2d::Footprint & footprint)
  {
    double result=0;
    for(int i=1;i<=16;++i) {
      const double length=.05*i;
      auto q=lookahead(path,p,length,true);q.a=heading;
      if(!poseFree(q,map,footprint)) {break;}
      result=length;
    }
    return result;
  }
  void begin(double heading,double current,double now,double scale)
  {blocked_.reset();heading_=heading;active_=true;deadline_=now+std::abs(wrap(heading-current))/std::max(.01,.25*scale)+6;}
  std::optional<Pose2> blocked_;
  Outcome outcome_{Outcome::idle};
  bool active_{false};double heading_{0},deadline_{0},cooldown_{0};
};
}
