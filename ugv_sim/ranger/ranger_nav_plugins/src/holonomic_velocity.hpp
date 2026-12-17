// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "navigation_geometry.hpp"

namespace ranger_nav_plugins
{
struct TranslationWindow
{
  double min_x,max_x,min_y,max_y,min_w,max_w,max_speed;
};

// Probe the tracking room on either side of the reference with the actual
// chassis orientation. Bias away from a close edge, but never move a goal,
// anticipate a pivot, or commit a velocity before DWB validates its sweep.
inline Pose2 balanceTarget(Pose2 target,const Pose2 & projection,double yaw,
  nav2_costmap_2d::Costmap2D & map,const nav2_costmap_2d::Footprint & footprint)
{
  const double length=distance(projection,target);
  if(length<.12) {return target;}
  const double nx=(projection.y-target.y)/length,ny=(target.x-projection.x)/length;
  auto room=[&](double sign) {
    for (int i=1;i<=6;++i) {
      const double d=.025*i;
      if(!poseFree({target.x+sign*d*nx,target.y+sign*d*ny,yaw},map,footprint)) {
        return d-.0125;
      }
    }
    return .15;
  };
  const double left=room(1.),right=room(-1.);
  const double shift=std::clamp(.35*(left-right),-.04,.04);
  const Pose2 adjusted{target.x+shift*nx,target.y+shift*ny,yaw};
  if(shift!=0. && poseFree(adjusted,map,footprint)) {
    target.x=adjusted.x;target.y=adjusted.y;
  }
  return target;
}

// Follow a new crab direction gradually while rolling. At rest select a
// fresh steering branch directly. A large turn needs a separate realignment.
inline double rollingBearing(double desired,double vx,double vy,double yaw_rate,double step)
{
  if(std::hypot(vx,vy)<.035 || std::abs(yaw_rate)>.04) {return desired;}
  const double previous=std::atan2(vy,vx);
  const double delta=wrap(desired-previous);
  if(std::abs(delta)>.38) {return desired;}
  return wrap(previous+std::clamp(delta,-step,step));
}
// Intersect the desired direction ray with the actual DWA acceleration window.
// Independent clipping of vx/vy would change the direction and recreate stairs.
inline std::optional<geometry_msgs::msg::Twist> alignedTranslation(
  double dx,double dy,double desired_speed,const TranslationWindow & window)
{
  const double length=std::hypot(dx,dy);
  if(!std::isfinite(length) || !std::isfinite(desired_speed) || length<1e-6 ||
    window.min_w>0 || window.max_w<0 || window.min_x>window.max_x ||
    window.min_y>window.max_y) {return std::nullopt;}
  dx/=length;dy/=length;
  double low=0,high=std::min(desired_speed,window.max_speed);
  auto intersect=[&](double direction,double minimum,double maximum) {
    if(std::abs(direction)<1e-9) {return minimum<=0 && maximum>=0;}
    double a=minimum/direction,b=maximum/direction;
    if(a>b) {std::swap(a,b);}
    low=std::max(low,a);high=std::min(high,b);return low<=high;
  };
  if(!intersect(dx,window.min_x,window.max_x) || !intersect(dy,window.min_y,window.max_y) ||
    !std::isfinite(high) || high<.001) {return std::nullopt;}
  geometry_msgs::msg::Twist v;v.linear.x=dx*high;v.linear.y=dy*high;return v;
}
}
