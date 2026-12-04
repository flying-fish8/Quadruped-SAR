#pragma once

#include "legged_kinematics.hpp"
#include "legged_skills.hpp"

namespace sar {
inline constexpr double rear_rise_time=2.16987386739, rear_hold_time=.99474, rear_return_time=2.81425;

inline double rear_smooth(double x){x=std::clamp(x,0.,1.);return x*x*(3.-2.*x);}

inline Joints rear_ik(const std::array<double,4>& fore,const std::array<double,4>& depth){
  Joints q{};
  for(int leg=0;leg<4;++leg){
    const double x=fore[leg],down=depth[leg],calf=leg==0?.200:.197;
    const double knee=std::acos(std::clamp((x*x+down*down-.211*.211-calf*calf)/(2*.211*calf),-1.,1.));
    q[leg*3+1]=float(std::atan2(x,down)-std::atan2(calf*std::sin(knee),.211+calf*std::cos(knee)));
    q[leg*3+2]=float(knee);
  }
  return q;
}

inline double com_ahead_of_rear(const SkillFeedback& f){
  // Nominal mass moments at zero joint angles, derived from the SDUog PROTO.
  constexpr double hip_mass=.609723,thigh_mass=.858702,calf_mass=.182229,total=10.870113;
  constexpr double leg_mass=hip_mass+thigh_mass+calf_mass;
  FootVector q_mass{-.03092646,-.00312926,-.01800495};
  for(int leg=0;leg<4;++leg){
    const double side=leg%2?-1.:1.;
    const double front=leg<2?1.:-1.;
    const FootVector hip_com{leg==2?0.:front*(-.00149199218),
      leg==2?0.:side*.000722521755,leg==2?0.:.000011584737};
    const FootVector ankle{.000000806145,.000004353183,leg==0?-.020929766:-.020866766};
    auto tibia=terrain_from_body(ankle,0.,-f.joints[leg*3+2]);
    tibia[0]+=.000006869616;
    tibia[1]-=side*.0184011252;
    tibia[2]-=.0172891061+.211*calf_mass;
    auto link=terrain_from_body(tibia,0.,-f.joints[leg*3+1]);
    for(int k=0;k<3;++k)link[k]+=hip_com[k];
    link[1]+=side*.0745*(thigh_mass+calf_mass);
    link=terrain_from_body(link,f.joints[leg*3],0.);
    q_mass[0]+=link[0]+front*.1955*leg_mass;
    q_mass[1]+=link[1]+side*.0508*leg_mass;
    q_mass[2]+=link[2];
  }
  for(auto& x:q_mass)x/=total;
  const auto com=terrain_from_body(q_mass,f.roll,f.pitch);
  return com[0]-.5*(terrain_from_body(foot_position(f.joints,2),f.roll,f.pitch)[0]+
                     terrain_from_body(foot_position(f.joints,3),f.roll,f.pitch)[0]);
}

inline Joints guided_rear_reference(const SkillFeedback& f,double progress,double mode,double rate,double com_ahead){
  constexpr double pre=1.67732872208,onset=1.04413961616,ramp=1.12573425123;
  const double frame=progress*rear_rise_time;
  const double lean=rear_smooth(frame/pre),rise=rear_smooth((frame-onset)/ramp);
  const bool returning=mode<0.;
  const double front=rear_smooth((frame-onset+.03786272402-(returning?.14:0.))/(ramp*.82));
  const double demand=.12*lean+rise,pitch=-f.pitch;
  double height=.316+.03888713487*lean+.195*std::sin(demand)*(.41900886295+.58099113705*rise);
  double body_x=.207*(1.-lean)+.03713222862*lean+(.02728278234-.03713222862)*rise;
  if(returning){
    const double sin=std::sin(3.141592653589793*progress),pulse=sin*sin;
    body_x+=.13618*pulse-.01020*std::clamp(pitch-demand,-.026,.026);
    height+=.06436*pulse;
  }
  const double transfer=rear_smooth((frame-onset+.10)/.55);
  const double tilt=demand+std::clamp(.34852716876*(demand-pitch)+.02134178401*rate,-.22,.22)*transfer;
  const double aft=-body_x+.04157748447*rise+.55826361231*std::clamp(com_ahead,-.07,.07)*transfer;
  const double down=.028-height,c=std::cos(tilt),s=std::sin(tilt);
  std::array<double,4> x{},depth{};
  for(int leg=0;leg<4;++leg){
    const double forward=leg<2?.391-body_x:aft;
    x[leg]=c*forward+s*down-(leg<2?.1955:-.1955);
    depth[leg]=s*forward-c*down;
  }
  auto q=rear_ik(x,depth);
  for(int leg=0;leg<2;++leg){
    q[leg*3+1]=float((1.-front)*q[leg*3+1]-1.26*front);
    q[leg*3+2]=float((1.-front)*q[leg*3+2]+2.45*front);
  }
  for(int leg:{2,3}){
    q[leg*3]-=float(.01543*rise*std::clamp(10.*std::sin(f.roll)*std::cos(f.pitch),-1.,1.));
    const double absolute=f.joints[leg*3+1]+pitch;
    const double moment=.197*std::sin(absolute+f.joints[leg*3+2]);
    const double force=.32843892972*(28.+25.*rise)/70.;
    q[leg*3+1]+=float(rise*std::clamp(-.08036488818*(pitch-demand),-.22,.22)-
                        force*(.211*std::sin(absolute)+moment));
    q[leg*3+2]-=float(force*moment);
  }
  return q;
}
}
