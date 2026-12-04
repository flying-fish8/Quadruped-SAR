#pragma once
#include "navigation.hpp"
#include "near_wall_sweep.hpp"

namespace sar {
// A turning gait can drift into a nearby wall. In cooperative mode, prefer
// a short, observed-free translation before turning with little clearance.
class CooperativeClearance {
 public:
  bool active() const { return active_; }
  void cancel(){active_=false;target_.reset();}
  void require_retreat(){active_=true;target_.reset();}
  std::array<float,3> axis_command(const Navigator& nav,XY pose,double yaw,const NearWallSweep* sweep=nullptr) const{
    const std::array<std::array<float,3>,4> primitives{{{.18f,0,0},{-.20f,0,0},{0,.15f,0},{0,-.15f,0}}};
    double best=-1.;
    std::array<float,3> out{};
    const double c=std::cos(yaw),s=std::sin(yaw);
    for(const auto& command:primitives){
      const double scale=.30/std::hypot(command[0],command[1]);
      XY end{pose.x+scale*(command[0]*c-command[1]*s),pose.y+scale*(command[0]*s+command[1]*c)};
      if(!safe_segment(nav,pose,end)||(sweep&&!sweep->permits(pose,yaw,command)))continue;
      // Prefer the commissioned forward/lateral gaits over repeated reverse.
      const double score=nav.clearance[nav.cell(end)]-(command[0]<0?.10:0.)+
          (sweep?.25*std::min(2.,sweep->clearance(end,yaw)):0.);
      if(score>best){best=score;out=command;}
    }
    return out;
  }


  bool engage(const Navigator& nav,XY pose,float turn){
    const int cell=nav.cell(pose);
    if(active_||cell<0||std::abs(turn)<.12||nav.clearance[cell]>=turn_clearance(nav))return false;
    active_=true;
    target_.reset();
    return true;
  }

  // Near the edge of the retreat buffer, a well-observed shallow forward arc
  // avoids an extra backing manoeuvre. Keep the full footprint in A*.
  bool shallow_arc(const Navigator& nav, XY pose, double yaw, double front,
                   const std::array<float,3>& proposed) const {
    const int cell = nav.cell(pose);
    const double turn = std::abs(proposed[2]);
    if (active_ || nav.measured_terrain || cell < 0 || front < .70 ||
        proposed[0] < .15f || std::abs(proposed[1]) > .02f || turn < .12 || turn > .19 ||
        nav.clearance[cell] >= turn_clearance(nav))
      return false;
    for (const double length : {0., .08, .16, .24}) {
      const double heading = yaw+.5*length*proposed[2]/proposed[0];
      const int next = nav.cell({pose.x+length*std::cos(heading),pose.y+length*std::sin(heading)});
      if (next < 0 || nav.odds[next] > -2 || nav.clearance[next] < .50) return false;
    }
    return true;
  }

  std::array<float,3> command(const Navigator& nav,XY pose,double yaw){
    const int start=nav.cell(pose);
    if(start<0)return {};
    if(nav.clearance[start]>=release_clearance(nav)){active_=false;target_.reset();return {};}
    if(!target_||!safe_segment(nav,pose,*target_))target_=find_target(nav,pose);
    if(!target_)return {};
    const double angle=std::atan2(target_->y-pose.y,target_->x-pose.x)-yaw;
    return {float(.18*std::cos(angle)),float(.15*std::sin(angle)),0.f};
  }

 private:
  static double turn_clearance(const Navigator& nav){return nav.measured_terrain?.36:.52;}
  static double release_clearance(const Navigator& nav){return nav.measured_terrain?.42:.58;}

  static bool safe_segment(const Navigator& nav,XY start,XY end){
    const int origin=nav.cell(start);
    const int goal=nav.cell(end);
    if(origin<0||goal<0||nav.clearance[goal]<release_clearance(nav))return false;
    for(int i=1;i<=10;++i){
      const double f=i*.1;
      int c=nav.cell({start.x+f*(end.x-start.x),start.y+f*(end.y-start.y)});
      if(c<0||nav.odds[c]>=0||nav.clearance[c]+.035<nav.clearance[origin])return false;
    }
    return true;
  }

  static std::optional<XY> find_target(const Navigator& nav,XY pose){
    double best=-1.;
    std::optional<XY> candidate;
    for(double length:{.24,.36,.48})
      for(int i=0;i<24;++i){
        const double bearing=i*6.283185307179586/24;
        const XY target{pose.x+length*std::cos(bearing),pose.y+length*std::sin(bearing)};
        if(!safe_segment(nav,pose,target))continue;
        const double score=std::min(.8,nav.clearance[nav.cell(target)])-.65*length;
        if(score>best){best=score;candidate=target;}
      }
    return candidate;
  }

  bool active_=false;
  std::optional<XY> target_;
};
}  // namespace sar
