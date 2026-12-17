// SPDX-License-Identifier: Apache-2.0
#include <exception>
#include "dwb_core/dwb_local_planner.hpp"
#include "dwb_core/exceptions.hpp"
#include "dwb_core/illegal_trajectory_tracker.hpp"
#include "drive_continuity.hpp"
#include "footprint_escape.hpp"
#include "heading_maneuver.hpp"
#include "holonomic_velocity.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace ranger_nav_plugins
{
#ifdef RANGER_NAV2_JAZZY
// Jazzy's public DWB command method translates the scorer's exception.
using DwbTrajectoryFailure = nav2_core::NoValidControl;
#else
using DwbTrajectoryFailure = dwb_core::NoLegalTrajectoriesException;
#endif

class DwbFootprintBlocked : public DwbTrajectoryFailure, public FootprintBlockage
{
public:
  DwbFootprintBlocked(const DwbTrajectoryFailure & failure, const Pose2 & target)
  : DwbTrajectoryFailure(failure), FootprintBlockage{target, false} {}
};

class ProgressDWBController : public dwb_core::DWBLocalPlanner
{
public:
  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> map) override
  {
    auto node = parent.lock();
    const auto parameter = name + ".footprint_escape_enabled";
    if (!node->has_parameter(parameter)) {node->declare_parameter(parameter, false);}
    footprint_escape_enabled_ = node->get_parameter(parameter).as_bool();
    dwb_core::DWBLocalPlanner::configure(parent, name, tf, map);
  }
  void deactivate() override {reference_.poses.clear();dwb_core::DWBLocalPlanner::deactivate();}
  void setSpeedLimit(const double & limit,const bool & percentage) override
  {
    const double maximum=node_.lock()->get_parameter(dwb_plugin_name_+".max_speed_xy").as_double();
    speed_scale_=speedLimitScale(limit,percentage,maximum);
    dwb_core::DWBLocalPlanner::setSpeedLimit(limit,percentage);
  }
  void setPlan(const nav_msgs::msg::Path & path) override
  {
    if(path.poses.empty()) {throw TrackingException("Empty holonomic reference");}
    if(sameStampedPath(reference_,path)) {return;}
    reference_=path;cursor_=0;furthest_=0;assist_.reset();heading_.reset();
    const auto pivot=nextPivot(points(path),0);
    active_end_=pivot?*pivot:path.poses.size()-1;
    loadSegment();
    cumulative_.assign(path.poses.size(),0);
    for(size_t i=1;i<path.poses.size();++i) {
      cumulative_[i]=cumulative_[i-1]+distance(planar(path.poses[i-1].pose),planar(path.poses[i].pose));
    }
  }
  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose,const geometry_msgs::msg::Twist & speed,
    nav2_core::GoalChecker * checker) override
  {
    geometry_msgs::msg::TwistStamped command;command.header=pose.header;
    rolling_=false;
    auto path=points(transformPath(reference_,pose.header.frame_id,*tf_));
    if(path.empty()) {throw TrackingException("No transformed holonomic reference");}
    const auto robot=planar(pose.pose);
    auto pivot=nextPivot(path,cursor_);
    while(pivot && distance(robot,path[*pivot])<.04 && std::abs(wrap(robot.a-path[*pivot].a))<.08) {
      cursor_=*pivot;pivot=nextPivot(path,cursor_);
    }
    const size_t end=pivot?*pivot:path.size()-1;
    if(end!=active_end_) {active_end_=end;loadSegment();heading_.reset();assist_.reset();}
    path.resize(end+1);
    // Use the same checked translation-then-rotation approach at the actual
    // goal. Keep both XY and yaw inside the global goal checker's tolerances.
    if(distance(robot,path.back())<.18) {
      auto * map=costmap_ros_->getCostmap();
      std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*map->getMutex());
      // Enter a pivot at 2.5 cm, but let the committed rotation absorb
      // small localization changes up to the existing 4 cm pivot tolerance.
      // Otherwise each noisy threshold crossing realigns all four wheels
      // for translation, then for rotation again, preventing useful yaw.
      const double approach_tolerance=heading_.active()?.04:.025;
      if(distance(robot,path.back())>approach_tolerance) {
        heading_.reset();
        const auto cap=std::min(.08*speed_scale_,std::hypot(speed.linear.x,speed.linear.y)+.03);
        command.twist=pursuit(robot,path.back(),false,1,.8,cap);
        const auto footprint=costmap_ros_->getRobotFootprint();
        if(!collisionFree(robot,command.twist,*map,footprint)) {
          geometry_msgs::msg::Pose tolerance;
          geometry_msgs::msg::Twist velocity_tolerance;
          std::optional<geometry_msgs::msg::Twist> approach;
          if(!pivot && checker && costmap_ros_->isCurrent() &&
            checker->getTolerances(tolerance,velocity_tolerance) &&
            std::abs(wrap(robot.a-path.back().a))<yaw(tolerance)) {
            approach=terminalTranslation(robot,path.back(),
              std::min(tolerance.position.x,tolerance.position.y),cap,*map,footprint);
          }
          if(!approach) {throwBlocked("Terminal approach is blocked",path.back());}
          command.twist=*approach;
          RCLCPP_INFO_THROTTLE(logger_,*clock_,1000,"Checked slow approach within goal tolerance");
        }
      } else {
        const Projection endpoint{path.size()-1,0,distance(robot,path.back()),path.back()};
        auto turn=heading_.compute(robot,speed,path,endpoint,*map,
          costmap_ros_->getRobotFootprint(),clock_->now().seconds(),speed_scale_,false,true);
        logTurn();
        if(turn) {command.twist=*turn;}
        else if(std::abs(wrap(path.back().a-robot.a))>.08) {
          throwBlocked("Terminal rotation is blocked", path.back(), true);
        }
      }
      remember(command.twist);assist_.reset();return command;
    }
    auto projection=project(path,robot,cursor_,3.0,true);cursor_=projection.index;
    double progress=cumulative_[cursor_];
    if(cursor_+1<path.size()) {progress+=projection.fraction*distance(path[cursor_],path[cursor_+1]);}
    furthest_=std::max(furthest_,progress);
    const double corner=cornerDistance(path,projection);
    // Shorten the pursuit chord through a bend. A 35 cm chord can
    // otherwise cut across the inner edge of the checked reference.
    auto target=bendTarget(path,projection,corner);
    auto * map=costmap_ros_->getCostmap();
    const double now=clock_->now().seconds();
    {
      std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*map->getMutex());
      const auto footprint=costmap_ros_->getRobotFootprint();
      if(!std::isfinite(corner) && distance(target,path.back())>.10) {
        target=balanceTarget(target,projection.pose,robot.a,*map,footprint);
      }
      const double tx=target.x-robot.x,ty=target.y-robot.y;
      target_x_=std::cos(robot.a)*tx+std::sin(robot.a)*ty;
      target_y_=-std::sin(robot.a)*tx+std::cos(robot.a)*ty;
      rolling_=!std::isfinite(corner) && projection.error<.09 &&
        distance(robot,path.back())>.20 && costmap_ros_->isCurrent();
      if(footprint_escape_enabled_ && costmap_ros_->isCurrent() &&
        heading_.persistentBlock(robot,now,*map,footprint)) {
        throw FootprintBlocked("Stalled after blocked optional turn",
          {robot.x,robot.y,heading_.target()},true);
      }
      auto turn=heading_.compute(robot,speed,path,projection,*map,footprint,now,speed_scale_,false);
      logTurn();
      if(turn) {command.twist=*turn;remember(command.twist);assist_.reset();
        return command;}
      // A lateral right-angle turn must reach its vertex before changing
      // direction; a long carrot would cut into the obstacle at the corner.
      if(std::isfinite(corner) && distance(robot,lookahead(path,projection,corner))>.05) {
        auto approach=pursuit(robot,target,false,1,.8,
          std::min(.12*speed_scale_,std::hypot(speed.linear.x,speed.linear.y)+.05));
        if(collisionFree(robot,approach,*map,costmap_ros_->getRobotFootprint())) {
          command.twist=approach;remember(approach);return command;
        }
      }
    }
    std::exception_ptr nominal_error;
    try {command=dwb_core::DWBLocalPlanner::computeVelocityCommands(pose,speed,checker);}
    catch(const TrackingException &) {nominal_error=std::current_exception();}
    const double dx=target.x-robot.x,dy=target.y-robot.y,d=std::hypot(dx,dy);
    const double vx=std::cos(robot.a)*command.twist.linear.x-std::sin(robot.a)*command.twist.linear.y;
    const double vy=std::sin(robot.a)*command.twist.linear.x+std::cos(robot.a)*command.twist.linear.y;
    double advancing=d>1e-6?(vx*dx+vy*dy)/d:0;
    if(advancing<.75*std::hypot(vx,vy)) {advancing=0;}
    const bool help=assist_.needed({furthest_,0,0},clock_->now().seconds(),advancing);
    if(!help && !nominal_error) {return command;}
    const double maximum=node_.lock()->get_parameter(dwb_plugin_name_+".max_speed_xy").as_double();
    auto candidate=pursuit(robot,target,false,1,.8,
      std::min({.12,maximum*speed_scale_,std::hypot(speed.linear.x,speed.linear.y)+.05}));
    std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*map->getMutex());
    auto turn=heading_.compute(robot,speed,path,projection,*map,costmap_ros_->getRobotFootprint(),now,speed_scale_,true);
    logTurn();
    if(turn) {command.twist=*turn;remember(command.twist);assist_.reset();return command;}
    if(collisionFree(robot,candidate,*map,costmap_ros_->getRobotFootprint())) {
      command.twist=candidate;
      // The next DWB iteration must remember the command actually executed,
      // not its rejected oscillating candidate.
      remember(candidate);
      RCLCPP_INFO_THROTTLE(logger_,*clock_,3000,
        "Progress assist: collision-checked holonomic tracking on retained path");
      return command;
    }
    if(nominal_error) {
      if (footprint_escape_enabled_ && distance(robot, target) > .025) {
        try {std::rethrow_exception(nominal_error);}
        catch (const DwbTrajectoryFailure & failure) {
          throw DwbFootprintBlocked(failure, target);
        }
      }
      std::rethrow_exception(nominal_error);
    }
    if (footprint_escape_enabled_ && help && distance(robot, target) > .025 &&
      std::hypot(candidate.linear.x, candidate.linear.y) > 1e-6 && costmap_ros_->isCurrent())
    {
      throw FootprintBlocked("Holonomic progress stalled at a blocked footprint", target);
    }
    return command;
  }
protected:
  dwb_msgs::msg::TrajectoryScore coreScoringAlgorithm(
    const geometry_msgs::msg::Pose2D & pose,const nav_2d_msgs::msg::Twist2D velocity,
    std::shared_ptr<dwb_msgs::msg::LocalPlanEvaluation> & results) override
  {
    auto node=node_.lock();
    auto value=[&](const std::string & key) {return node->get_parameter(dwb_plugin_name_+"."+key).as_double();};
    const double dt=value("sim_period");
    TranslationWindow window{
      std::max(value("min_vel_x")*speed_scale_,velocity.x+value("decel_lim_x")*dt),
      std::min(value("max_vel_x")*speed_scale_,velocity.x+value("acc_lim_x")*dt),
      std::max(value("min_vel_y")*speed_scale_,velocity.y+value("decel_lim_y")*dt),
      std::min(value("max_vel_y")*speed_scale_,velocity.y+value("acc_lim_y")*dt),
      velocity.theta+value("decel_lim_theta")*dt,velocity.theta+value("acc_lim_theta")*dt,
      value("max_speed_xy")*speed_scale_};
    // A uniform vx/vy lattice quantizes the wheel angle, especially around
    // zero speed. Try exact directional samples first, reducing speed if
    // the full DWB prediction cannot clear the bend. All critics run.
    if(rolling_) {
      const double desired=std::atan2(target_y_,target_x_);
      const double bearing=rollingBearing(desired,velocity.x,velocity.y,velocity.theta,.45*dt);
      const double cap=std::min(.18,.75*std::hypot(target_x_,target_y_));
      double tried=INFINITY;
      for(double limit:{cap,.135,.095,.065,.045}) {
        if(limit>cap) {continue;}
        auto candidate=alignedTranslation(std::cos(bearing),std::sin(bearing),limit,window);
        if(!candidate) {continue;}
        nav_2d_msgs::msg::Twist2D v;
        v.x=cleanAxis(candidate->linear.x);v.y=cleanAxis(candidate->linear.y);
        const double magnitude=std::hypot(v.x,v.y);
        if(magnitude>=tried-1e-5) {continue;}
        tried=magnitude;
        auto trajectory=traj_generator_->generateTrajectory(pose,velocity,v);
        try {
          auto score=scoreTrajectory(trajectory);
          if(!std::isfinite(score.total) || score.total<0) {continue;}
          auto * grid=costmap_ros_->getCostmap();
          if(!collisionFree({pose.x,pose.y,pose.theta},*candidate,*grid,
              costmap_ros_->getRobotFootprint())) {continue;}
          if(results) {
            results->twists.push_back(score);
            results->best_index=results->worst_index=results->twists.size()-1;
          }
          return score;
        } catch(const dwb_core::IllegalTrajectoryException &) {}
      }
    }
    dwb_msgs::msg::TrajectoryScore best;best.total=-1;
    std::exception_ptr failure;
    try {best=dwb_core::DWBLocalPlanner::coreScoringAlgorithm(pose,velocity,results);}
    catch(const dwb_core::NoLegalTrajectoriesException &) {failure=std::current_exception();}
    auto aligned=alignedTranslation(target_x_,target_y_,.7*std::hypot(target_x_,target_y_),window);
    if(aligned) {
      nav_2d_msgs::msg::Twist2D v;v.x=aligned->linear.x;v.y=aligned->linear.y;
      auto trajectory=traj_generator_->generateTrajectory(pose,velocity,v);
      try {
        // This is an extra DWB candidate, checked by ALL ordinary critics,
        // including footprint collision and mode constraints before selection.
        auto score=scoreTrajectory(trajectory,best.total);
        if(results) {results->twists.push_back(score);}
        if(best.total<0 || score.total<best.total) {
          best=score;
          if(results) {results->best_index=results->twists.size()-1;}
        }
      } catch(const dwb_core::IllegalTrajectoryException &) {}
    }
    if(best.total<0 && failure) {std::rethrow_exception(failure);}
    // Canonicalize arithmetic residue before DWB debrief and the downstream
    // stopping-distance check. Never mix adjoining commands or invent motion.
    auto & v = best.traj.velocity;
    v.x = cleanAxis(v.x);
    v.y = cleanAxis(v.y);
    v.theta = cleanAxis(v.theta);
    return best;
  }
private:
  void logTurn()
  {
    using Outcome=HeadingManeuver::Outcome;
    const auto state=heading_.outcome();
    if(state==last_turn_) {return;}
    last_turn_=state;
    if(state==Outcome::idle) {return;}
    const char * reason=state==Outcome::braking?"braking":state==Outcome::rotating?"rotating":
      state==Outcome::completed?"completed":state==Outcome::blocked?"blocked":"timed out";
    RCLCPP_INFO(logger_,"Holonomic turn %s, target %.3f rad",reason,heading_.target());
  }
  HeadingManeuver::Outcome last_turn_{HeadingManeuver::Outcome::idle};
  [[noreturn]] void throwBlocked(const char * message, const Pose2 & target, bool rotate = false)
  {
    if (footprint_escape_enabled_) {throw FootprintBlocked(message, target, rotate);}
    throw TrackingException(message);
  }

  void loadSegment()
  {
    auto segment=reference_;
    segment.poses.assign(reference_.poses.begin()+cursor_,reference_.poses.begin()+active_end_+1);
    dwb_core::DWBLocalPlanner::setPlan(segment);
  }
  void remember(const geometry_msgs::msg::Twist & command)
  {
    nav_2d_msgs::msg::Twist2D actual;
    actual.x=command.linear.x;actual.y=command.linear.y;actual.theta=command.angular.z;
    for(auto & critic:critics_) {
      if(critic->getName()=="Oscillation") {critic->reset();}
      critic->debrief(actual);
    }
  }
  HeadingManeuver heading_;
  nav_msgs::msg::Path reference_;
  size_t cursor_{0},active_end_{0};double furthest_{0};
  std::vector<double> cumulative_;
  ProgressAssist assist_;
  double speed_scale_{1.0};
  double target_x_{0},target_y_{0};
  bool rolling_{false};
  bool footprint_escape_enabled_{false};
};
}
PLUGINLIB_EXPORT_CLASS(ranger_nav_plugins::ProgressDWBController,nav2_core::Controller)
