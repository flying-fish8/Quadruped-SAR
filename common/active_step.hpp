#pragma once
#include "low_gait_policy.hpp"
#include "step_lookahead.hpp"

namespace sar {

class ActiveStep {
 public:
  ActiveStep(const std::string& model,bool trial,bool allow_rough=false)
      : policy_(model),trial_(trial),allow_rough_(trial||allow_rough) {
    if(!policy_.active_step())throw std::runtime_error("Expected active-step ONNX policy");
  }
  bool busy() const {return phase_!=Phase::Idle&&phase_!=Phase::Blocked;}
  bool unavailable() const {return phase_==Phase::Blocked;}
  bool owns() const {return phase_==Phase::Drive||phase_==Phase::Settle;}
  const Joints& target() const {return target_;}
  double ground() const {return floor_;}
  std::optional<double> entry_ground() const {return busy()?std::optional(start_floor_):std::nullopt;}
  double heading(double current) const {return busy()?yaw_:current;}
  std::string_view reason() const {return reason_;}
  std::string_view state() const {
    constexpr std::array names{"gait","terrain_assessment","terrain_lower","traversing",
                               "terrain_settle","terrain_stand","gait_restart","unavailable"};
    return names[unsigned(phase_)];
  }

  SkillAction update(const SkillFeedback& f,const LeggedSkills& motion,const StepObservation& view,
                     const SupportPlane& support,double scan_at,bool clearance,bool intent,bool tick,
                     const Joints& dq,const Command& gyro,const FootVector& velocity,SkillAction external,
                     bool use_residual=true) {
    if(unavailable())return SkillAction::None;
    if(external==SkillAction::Stop&&busy())return fail("step_emergency");
    if(phase_==Phase::Idle){
      const double bound=trial_?.046:.034;
      if(external==SkillAction::Stop||!intent||!clearance||f.time-scan_at>.23||!motion.gait()||
         !support.measured||!f.upright(.17)||f.time<retry_at_||view.edge<.32||view.edge>.81||
         view.wall<view.edge+.09||view.rise<.016||view.rise>bound||(view.rough&&!allow_rough_)){
        votes_=0;
        return SkillAction::None;
      }
      if(last_scan_==scan_at)return SkillAction::None;
      if(scan_at-last_scan_>.17||std::abs(view.rise-voted_rise_)>.010||
         std::abs(view.edge-voted_edge_)>.13||view.rough!=rough_)votes_=0;
      last_scan_=scan_at;voted_rise_=view.rise;voted_edge_=view.edge;rough_=view.rough;
      if(++votes_<3)return SkillAction::None;
      x_=f.x;y_=f.y;yaw_=f.yaw;
      edge_=view.edge;
      rise_=view.rise;
      last_raised_=view.raised_end;
      floor_=start_floor_=support.median;
      enter(Phase::Prepare,f.time,rough_?"observed_low_roughness":"observed_active_step");
      return SkillAction::None;
    }
    if(!clearance||f.time-scan_at>.24)return fail(clearance?"step_sensor_stale":"step_peer_clearance");
    const double s=std::sin(yaw_),c=std::cos(yaw_);
    const double along=(f.x-x_)*c+(f.y-y_)*s;
    const double cross=-(f.x-x_)*s+(f.y-y_)*c;
    const double error=std::remainder(f.yaw-yaw_,LowGaitPolicy::tau);
    if(!f.upright(.39)||std::abs(cross)>.30||std::abs(error)>.44)return fail("step_alignment");
    if(view.wall<.33)return fail("step_new_obstacle");

    if(phase_==Phase::Prepare){
      if(f.still()&&f.feet==15&&support.measured&&support.spread<.016){
        enter(Phase::Lower,f.time,"step_support_verified");
        return SkillAction::Lower;
      }
      if(f.time-since_>2.8)return fail("step_entry_support");
    }else if(phase_==Phase::Lower){
      if(motion.owner_name()=="posture"&&motion.outcome()=="complete"&&f.still()&&f.feet==15){
        policy_.reset();
        target_=f.joints;
        last_progress_=last_support_=f.time;
        best_=along;stable_= -1.;
        enter(Phase::Drive,f.time,"active_step_policy");
      }else if(f.time-since_>4.2)return fail("step_lower_failed");
    }else if(owns()){
      if(support.measured)last_support_=f.time;
      if(f.time-last_support_>.14||f.height-floor_<.15||f.angular_speed>5.5)
        return fail("step_contact_guard");
      if(phase_==Phase::Drive){
        if(support.measured&&tick)floor_=.65*floor_+.35*support.median;
        if(along>best_+.052){best_=along;last_progress_=f.time;}
        if(f.time-last_progress_>4.6||f.time-since_>27.)return fail("step_motion_timeout");
        const bool rear_loaded=(f.feet&12)==12;
        const auto rear_x=[&](int i){return along+std::cos(error)*support.feet[i][0]-std::sin(error)*support.feet[i][1];};
        const double rear_min=std::min(rear_x(2),rear_x(3));
        const double rear_z=f.height+std::min(support.feet[2][2],support.feet[3][2])-.028;
        // The two-lane edge estimate is along the robot's approach heading.
        // Leave room for an oblique edge and for rear-foot motion while settling.
        const bool on_deck=!rough_&&view.level_ahead&&support.spread<.006&&
                           rear_min>edge_+.10&&rear_z>start_floor_+.52*rise_;
        if(view.raised_end>0.)last_raised_=std::max(last_raised_,along+view.raised_end);
        // In the complex-terrain trial the ground can return to its original
        // height. Keep walking until the rear support is past the last returns.
        const bool flat_exit=allow_rough_&&along>edge_+.72&&rear_min>last_raised_+.025&&
            std::abs(support.median-start_floor_)<.010;
        const bool level=support.measured&&support.spread<.015&&f.upright(.20)&&f.feet==15;
        if(rear_loaded&&(on_deck||flat_exit)&&level){
          if(stable_<0.)stable_=f.time;
          if(f.time-stable_>.037){
            origin_=target_;
            enter(Phase::Settle,f.time,flat_exit?"step_level_ground_restored":"step_rear_support_established");
            return SkillAction::None;
          }
        }else stable_=-1.;
        if(tick){
          try{
            target_=policy_.step(f,dq,gyro,projected_gravity(f.roll,f.pitch),velocity,.18f,
                LowGaitPolicy::heading_request(error,cross),{floor_,rise_},use_residual);
          }catch(const std::exception&){
            return fail("step_policy_inference");
          }
        }
      }else{
        const double u=std::clamp((f.time-since_)/.58,0.,1.);
        const double w=u*u*(3.-2.*u);
        const auto neutral=LowGaitPolicy::step_reference(0.,0.,0.,0.);
        for(size_t i=0;i<target_.size();++i)target_[i]=float(origin_[i]+w*(neutral[i]-origin_[i]));
        if(u>=1.&&f.feet==15&&f.still()&&support.measured&&support.spread<.018){
          enter(Phase::Stand,f.time,"step_exit_supported");
          return SkillAction::Stand;
        }
        if(f.time-since_>2.2)return fail("step_exit_support");
      }
    }else if(phase_==Phase::Stand){
      if(motion.owner_name()=="posture"&&motion.outcome()=="complete"&&f.still()&&f.feet==15){
        enter(Phase::Handoff,f.time,"step_upright");
        return SkillAction::Walk;
      }
      if(f.time-since_>4.4)return fail("step_stand_failed");
    }else{
      if(motion.gait()){
        votes_=0;retry_at_=f.time+4.;
        enter(Phase::Idle,f.time,"active_step_passed");
      }else if(f.time-since_>2.3)return fail("step_handoff_failed");
    }
    return SkillAction::None;
  }

 private:
  enum class Phase {Idle,Prepare,Lower,Drive,Settle,Stand,Handoff,Blocked};
  LowGaitPolicy policy_;
  bool trial_,allow_rough_,rough_=false;
  Phase phase_=Phase::Idle;
  std::string_view reason_="monitoring";
  Joints target_{},origin_{};
  int votes_=0;
  double x_=0.,y_=0.,yaw_=0.,edge_=0.,rise_=0.,floor_=0.,start_floor_=0.;
  double since_=0.,retry_at_=0.,best_=0.,last_progress_=0.,last_support_=0.,stable_=-1.;
  double last_scan_=-10.,voted_rise_=0.,voted_edge_=0.,last_raised_=0.;

  void enter(Phase phase,double time,std::string_view reason){phase_=phase;since_=time;reason_=reason;}
  SkillAction fail(std::string_view reason){phase_=Phase::Blocked;reason_=reason;return SkillAction::Stop;}
};
}
