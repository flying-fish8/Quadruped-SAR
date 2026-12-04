#pragma once

#include "navigation.hpp"

namespace sar {
// Guard the leg sweep with close lidar returns above the robot's own body.
// The planner's raster and forward range do not capture an oblique corner.
class NearWallSweep {
 public:
  struct Pose {XY position; double yaw;};
  std::vector<XY> obstacles;

  static Pose advance(XY p,double yaw,const std::array<float,3>& cmd,double time){
    const double turn=time*cmd[2];
    const double heading=yaw+.5*turn;
    const double scale=std::abs(turn)<1e-6?time:time*std::sin(.5*turn)/(.5*turn);
    const double c=std::cos(heading),s=std::sin(heading);
    return {{p.x+scale*(cmd[0]*c-cmd[1]*s),p.y+scale*(cmd[0]*s+cmd[1]*c)},wrap(yaw+turn)};
  }

  bool permits(XY pose, double yaw, const std::array<float,3>& command) const {
    if(obstacles.empty()||command==std::array<float,3>{})return true;
    const double start=clearance(pose,yaw);
    for(double time:{.20,.40,.60}){
      const auto next=advance(pose,yaw,command,time);
      const double margin=clearance(next.position,next.yaw);
      if(margin<1. && (start>=1.||margin<start-.012))return false;
    }
    return true;
  }

  double clearance(XY pose,double yaw,XY* nearest_point=nullptr) const {
    double nearest=4.;
    const double c=std::cos(yaw),s=std::sin(yaw);
    for(const auto point:obstacles){
      const double x=point.x-pose.x,y=point.y-pose.y;
      // Rounded envelope covers the nominal toe span and turning drift.
      const double along=std::max(0.,std::abs(x*c+y*s)-.16);
      const double across=std::abs(-x*s+y*c);
      const double margin=std::hypot(along/.15,across/.24);
      if(margin<nearest){
        nearest=margin;
        if(nearest_point)*nearest_point=point;
      }
    }
    return nearest;
  }
};
}
