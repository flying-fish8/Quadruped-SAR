#pragma once
#include <algorithm>
#include <array>
#include <cmath>

namespace sar {

struct MotionFeedback {
  double time, x, y, yaw, roll, pitch;
  bool translation_clear=false;
  bool turn_clear=false;
  bool surface_recovery=false;
  bool compact_surface=false;
  double lateral_error=0.;
};

// The planner asks for a body twist. Motion skills can condition the request
// before the RL backend, independently of navigation and motor torque limits.
class LeggedMotion {
 public:
  enum class Skill { Hold, Walk, LowSpeedRecovery, AnchoredTurn, SurfaceRecovery };
  Skill skill() const {return skill_;}

  std::array<float,3> apply(std::array<float,3> requested, const MotionFeedback& sense){
    const double speed=std::hypot(requested[0],requested[1]);
    const double yaw=std::abs(requested[2]);
    if(speed==0 && yaw==0){
      reset();
      return requested;
    }
    if(speed==0 && yaw>=.15 && sense.turn_clear){
      if(skill_!=Skill::AnchoredTurn){
        x_=sense.x;
        y_=sense.y;
      }
      skill_=Skill::AnchoredTurn;
      measured_at_=-1.;
      burst_end_=0.;
      const double dx=x_-sense.x,dy=y_-sense.y;
      if(std::hypot(dx,dy)>.018){
        const double c=std::cos(sense.yaw),s=std::sin(sense.yaw);
        requested[0]=float(std::clamp(.85*(c*dx+s*dy),-.065,.065));
        requested[1]=float(std::clamp(.85*(-s*dx+c*dy),-.065,.065));
      }
      return requested;
    }
    skill_=Skill::Walk;
    const bool creeping=sense.translation_clear&&speed>=.025&&speed<.115&&yaw<.13;
    const bool on_surface=sense.surface_recovery&&requested[0]>.14&&yaw<.24;
    if(creeping||on_surface){
      if(measured_at_<0){
        x_=sense.x;
        y_=sense.y;
        measured_at_=sense.time;
      }
      const double elapsed=sense.time-measured_at_;
      if(elapsed>=1.25){
        const double c=std::cos(sense.yaw),s=std::sin(sense.yaw);
        const double projected=((sense.x-x_)*(c*requested[0]-s*requested[1])
                          +(sense.y-y_)*(s*requested[0]+c*requested[1]))/speed;
        if(projected<speed*elapsed*.35 && sense.time>=retry_at_){
          burst_end_=sense.time+(creeping?.72+6.*speed:.90);
          retry_at_=sense.time+1.75;
          side_=-side_;
        }
        x_=sense.x;
        y_=sense.y;
        measured_at_=sense.time;
      }
      if(sense.time<burst_end_){
        if(creeping){
          skill_=Skill::LowSpeedRecovery;
          requested[0]*=float(.18/speed);
          requested[1]*=float(.18/speed);
        }else{
          skill_=Skill::SurfaceRecovery;
          requested[0]=sense.compact_surface?.18f:.20f;
          if(sense.compact_surface){
            const double side=std::abs(sense.lateral_error)>.025
                ?-std::copysign(1.,sense.lateral_error):side_;
            requested[1]=float(side*.065);
          }else requested[1]=float(side_*.10);
        }
      }
    }else{
      measured_at_=-1.;
      burst_end_=0.;
    }
    const double tilt=std::max(std::abs(sense.roll),std::abs(sense.pitch));
    if(tilt>.24&&speed>0){
      requested[0]=std::clamp(requested[0],-.16f,.16f);
      requested[1]=std::clamp(requested[1],-.10f,.10f);
      requested[2]=std::clamp(requested[2],-.16f,.16f);
    }
    return requested;
  }

 private:
  void reset(){
    skill_=Skill::Hold;
    measured_at_=-1.;
    burst_end_=retry_at_=0.;
  }

  int side_=1;
  Skill skill_=Skill::Hold;
  double x_=0.,y_=0.,measured_at_=-1.,burst_end_=0.,retry_at_=0.;
};
}  // namespace sar
