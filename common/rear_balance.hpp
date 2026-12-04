#pragma once

#include "low_gait_policy.hpp"
#include "rear_guide.hpp"

namespace sar {

class RearBalance {
 public:
  static constexpr double kp=70., kd=2.4, torque_limit=24.;

  RearBalance(const std::string& path,const char* log):policy_(path,true) {
    if(log&&*log){
      log_.open(log);
      if(!log_)throw std::runtime_error("Cannot open rear balance telemetry");
      log_<<"t,state,outcome,progress,mode,height,pitch_up,roll,feet,fore_n,rear_left_n,rear_right_n,rear_knee_z,hold_s,com_ahead_m\n";
    }
  }

  bool owns() const {return stage_==Stage::Rise||stage_==Stage::Hold||stage_==Stage::Return||
                           stage_==Stage::Catch;}
  bool braces_stop(const SkillFeedback& f) const {return braced_stop_&&f.upright(.36)&&f.height>.23;}
  const Joints& stop_pose() const {return stop_pose_;}
  std::string_view state() const {
    constexpr std::array names{"idle","rear_rise","rear_hold","rear_return","front_support",
                               "stand","gait_restart","complete","failed"};
    return names[unsigned(stage_)];
  }
  const Joints& target() const {return targets_;}

  SkillAction update(const SkillFeedback& f,const LeggedSkills& motion,SkillAction input,bool tick,
                     const Joints& dq,const Command& angular,const FootVector& velocity) {
    if(input==SkillAction::Stop){
      if(owns()||stage_==Stage::Stand||stage_==Stage::Restart){
        braced_stop_=f.feet==15&&f.upright(.26)&&f.height>.26;
        stop_pose_=f.joints;
        fail("emergency_stop");
      }
      return input;
    }
    if(motion.gait()||motion.handoff())braced_stop_=false;
    if(owns()){
      if(f.pitch< -1.43||f.pitch>.48||std::abs(f.roll)>.49||f.height<.18||f.angular_speed>6.2){
        fail("posture_guard");
        return SkillAction::Stop;
      }
      if(knee_z(f)<.044){
        fail("rear_knee_clearance");
        return SkillAction::Stop;
      }
      const double forward=terrain_from_body(velocity,f.roll,f.pitch)[0];
      if(stage_==Stage::Catch){
        if(f.upright(.28)&&f.height>.25&&f.feet==15&&f.still()){
          enter(Stage::Stand,f.time);
          return SkillAction::Stand;
        }
        if(f.time-started_>1.3){fail("front_support_unverified");return SkillAction::Stop;}
        if(tick)targets_=front_support(f,forward);
        return SkillAction::None;
      }
      if(policy_.guided_rear()&&f.feet==12&&f.pitch>-.68&&f.pitch<.10&&forward>.27&&
         com_ahead_of_rear(f)>.08){
        origin_=f.joints;
        outcome_="forward_balance_lost";
        enter(Stage::Catch,f.time);
        return SkillAction::None;
      }
      if(!(f.feet&12)){
        if(f.time-rear_at_>.15){fail("rear_support_lost");return SkillAction::Stop;}
      }else rear_at_=f.time;
      const double since=f.time-started_;
      if(stage_==Stage::Rise){
        progress_=std::min(1.,since/(policy_.guided_rear()?rear_rise_time:3.));
        if(progress_>=1.)enter(Stage::Hold,f.time);
      }else if(stage_==Stage::Hold){
        if(stable(f)){
          if(stable_at_<0.)stable_at_=f.time;
          held_=std::max(held_,f.time-stable_at_);
        }else stable_at_=-1.;
        if(input==SkillAction::Stand||since>=(policy_.guided_rear()?rear_hold_time:1.7)){
          exit_progress_=progress_;
          enter(Stage::Return,f.time);
        }
      }else{
        progress_=policy_.guided_rear()?exit_progress_*(1.-rear_smooth(since/rear_return_time)):
                                       std::max(0.,exit_progress_-(since/2.9));
        if(progress_==0.&&f.feet==15&&f.upright(.25)&&f.still()&&f.height>.25){
          enter(Stage::Stand,f.time);
          return SkillAction::Stand;
        }
        if(since>4.){fail("landing_unverified");return SkillAction::Stop;}
      }
      if((input==SkillAction::Stand||input==SkillAction::Walk)&&stage_==Stage::Rise){
        exit_progress_=progress_;
        enter(Stage::Return,f.time);
      }
      if(tick){
        try{
          targets_=predict(f,dq,angular,velocity);
        }catch(const std::exception&){
          fail("policy_inference");return SkillAction::Stop;
        }
      }
      return SkillAction::None;
    }
    if(stage_==Stage::Stand){
      if(motion.owner_name()=="posture"&&(motion.outcome()=="complete"||motion.outcome()=="already_upright")
         &&f.feet==15&&f.still()&&f.upright(.25)){
        enter(Stage::Restart,f.time);
        return SkillAction::Walk;
      }
      if(f.time-started_>3.){
        fail("stand_unverified");
        return SkillAction::Stop;
      }
      return SkillAction::None;
    }
    if(stage_==Stage::Restart){
      if(motion.gait()){
        if(outcome_=="forward_balance_lost")fail("forward_balance_lost");
        else if(held_>=.60){enter(Stage::Complete,f.time);outcome_="complete";}
        else fail("rear_hold_unverified");
      }else if(f.time-started_>2.){
        fail("handoff_unverified");
        return SkillAction::Stop;
      }
      return SkillAction::None;
    }
    if(input!=SkillAction::Rear)return input;
    if(!motion.gait()||!f.still()||!f.upright(.18)||f.feet!=15||f.height<.26){
      fail("entry_unverified");
      return SkillAction::None;
    }
    origin_=targets_=f.joints;
    progress_=held_=0.;
    stable_at_=-1.;
    rear_at_=f.time;
    outcome_="running";
    policy_.reset();
    enter(Stage::Rise,f.time);
    return SkillAction::None;
  }

  void log(const SkillFeedback& f,bool tick){
    if(log_&&tick)
      log_<<f.time<<','<<state()<<','<<outcome_<<','<<progress_<<','<<mode()<<','<<f.height<<','
          <<-f.pitch<<','<<f.roll<<','<<f.feet<<','<<f.load[0]+f.load[1]<<','<<f.load[2]<<','
          <<f.load[3]<<','<<knee_z(f)<<','<<held_<<','<<com_ahead_of_rear(f)<<std::endl;
  }

 private:
  enum class Stage {Idle,Rise,Hold,Return,Catch,Stand,Restart,Complete,Failed};
  Stage stage_=Stage::Idle;
  LowGaitPolicy policy_;
  Joints origin_{}, targets_{}, stop_pose_{};
  std::ofstream log_;
  double started_=0.,progress_=0.,exit_progress_=1.,rear_at_=0.,stable_at_=-1.,held_=0.;
  std::string_view outcome_="ready";
  bool braced_stop_=false;

  void enter(Stage next,double now){stage_=next;started_=now;}
  void fail(std::string_view reason){stage_=Stage::Failed;outcome_=reason;}
  double mode() const {return stage_==Stage::Rise?1.:stage_==Stage::Return?-1.:0.;}
  static double smooth(double u){u=std::clamp(u,0.,1.);return u*u*(3.-2.*u);}
  static bool stable(const SkillFeedback& f){
    return f.feet==12&&f.pitch<-1.&&f.pitch>-1.29&&std::abs(f.roll)<.20&&
           f.angular_speed<.35&&f.speed<.07&&f.load[2]>12.&&f.load[3]>12.;
  }
  static double knee_z(const SkillFeedback& f){
    double minimum=1.;
    for(int leg:{2,3}){
      const double hip=f.joints[leg*3], thigh=f.joints[leg*3+1];
      const double y=leg==2?.0745:-.0745;
      const FootVector local{-.1955+.211*std::sin(thigh),
        std::copysign(.0508,y)+y*std::cos(hip)+.211*std::cos(thigh)*std::sin(hip),
        y*std::sin(hip)-.211*std::cos(thigh)*std::cos(hip)};
      minimum=std::min(minimum,f.height+terrain_from_body(local,f.roll,f.pitch)[2]);
    }
    return minimum;
  }
  Joints front_support(const SkillFeedback& f,double forward) const {
    auto q=origin_;
    const double reach=.29+.10*std::clamp(forward,0.,.65);
    for(int leg:{0,1}){
      const double side=leg==0?1.:-1.;
      const auto toe=body_from_terrain({reach,side*.127,.031-f.height},f.roll,f.pitch);
      leg_target(q,leg,toe[0]-.1955,toe[1]-side*.0508,toe[2]);
    }
    const double blend=smooth((f.time-started_)/.105);
    for(int i=0;i<6;++i)q[i]=float(origin_[i]+blend*(q[i]-origin_[i]));
    return q;
  }
  static Joints upright_reference(double transfer){
    const double x=-.012+.104*transfer,down=.288+.019*transfer;
    return rear_ik({x,x,x,x},{down,down,down,down});
  }
  Joints predict(const SkillFeedback& f,const Joints& dq,const Command& angular,const FootVector& velocity) {
    const double p=progress_,rise=smooth((p-.34)/.66),demand=1.12*rise;
    const bool guided=policy_.guided_rear();
    const double blend=stage_==Stage::Rise?smooth((f.time-started_)/(guided?.18:.32)):1.;
    constexpr Joints balance{0.f,-1.06f,1.76f,0.f,-1.06f,1.76f,
                              0.f,-1.50959f,1.42319f,0.f,-1.50959f,1.42319f};
    const auto stand=upright_reference(0.),base=upright_reference(smooth(p/.43));
    auto target=base;
    for(size_t i=0;i<target.size();++i)target[i]=float((1.-rise)*base[i]+rise*balance[i]);
    for(int leg:{2,3}){
      target[3*leg]+=float(rise*(-.0211*(leg==2?1.:-1.)+std::clamp(.50*f.roll,-.095,.095)));
      target[3*leg+1]+=float(rise*(-.0683+std::clamp(1.25*(f.pitch+demand)-.024*angular[1],-.26,.26)));
      target[3*leg+2]-=float(.1264*rise);
    }
    std::array<float,LowGaitPolicy::size> obs{};
    const auto gravity=projected_gravity(f.roll,f.pitch);
    for(size_t i=0;i<3;++i){
      obs[i]=angular[i];obs[3+i]=gravity[i];obs[10+i]=float(velocity[i]);
    }
    obs[6]=float(p);obs[7]=float(mode());obs[9]=float((f.height-.31)*5.);
    if(guided){
      const double com=com_ahead_of_rear(f);
      obs[8]=float(com*4.);
      target=guided_rear_reference(f,p,mode(),-angular[1],com);
    }
    for(size_t i=0;i<target.size();++i){obs[13+i]=f.joints[i]-stand[i];obs[25+i]=dq[i]*.1f;}
    for(size_t i=0;i<4;++i)obs[49+i]=float(std::clamp(f.load[i]/55.,0.,2.));
    obs[53]=float(std::sin(3.141592653589793*p));obs[54]=float(std::cos(3.141592653589793*p));
    const auto& correction=policy_.residual(obs);
    const double amp=guided?.13:.22+.30*std::abs(mode())*smooth(p/.20);
    for(size_t i=0;i<target.size();++i)target[i]=float((1.-blend)*origin_[i]+blend*(target[i]+amp*correction[i]));
    return target;
  }
};

}  // namespace sar
