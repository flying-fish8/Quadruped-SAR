#pragma once
#include "low_gait_policy.hpp"
#include "traverse_lookahead.hpp"

namespace sar {

struct PassageEvidence {
  TraverseObservation view;
  double scan_at=-100.;
  bool peers_clear=false, fore=false, aft=false;
};

// The navigation layer can offer a local crossing; entry and release depend on
// observed geometry and the existing skill owner's support and posture checks.
class LowPassage {
 public:
  explicit LowPassage(const std::string& model) : policy_(model) {
    if(!policy_.passage())throw std::runtime_error("Low passage requires the v2 low gait policy");
  }
  bool busy() const {return state_!=State::Idle&&state_!=State::Blocked;}
  bool unavailable() const {return state_==State::Blocked;}
  bool owns() const {return state_==State::Drive||state_==State::Settle;}
  const Joints& target() const {return target_;}
  std::string_view state() const {
    constexpr std::array names{"gait","terrain_assessment","terrain_lower","traversing",
                               "terrain_settle","terrain_stand","gait_restart","unavailable"};
    return names[unsigned(state_)];
  }
  std::string_view reason() const {return reason_;}

  SkillAction update(const SkillFeedback& f, const LeggedSkills& motion, const PassageEvidence& e,
                     bool intent, bool policy_tick, const Joints& dq, const Command& omega,
                     const FootVector& velocity, SkillAction external,bool use_residual=true) {
    if(unavailable())return SkillAction::None;
    if(external==SkillAction::Stop)return busy()?fail("terrain_emergency_stop"):SkillAction::None;
    const auto& view=e.view;
    const bool observed=f.time-e.scan_at<.24;
    if(state_==State::Idle){
      if(!intent||!observed||!motion.gait()||!e.peers_clear||
         !f.upright(.16)||f.time<retry_at_||view.roof_edge>=.80){
        votes_=0;
        return SkillAction::None;
      }
      if(e.scan_at==voted_at_)return SkillAction::None;
      if(e.scan_at-voted_at_>.17)votes_=0;
      voted_at_=e.scan_at;
      if(++votes_<3)return SkillAction::None;
      if(view.overhead<.255||view.overhead>.315||e.fore||e.aft||view.roof_edge<.40){
        return fail("roof_clearance_unverified");
      }
      ceiling_=view.overhead;
      x_=f.x;y_=f.y;yaw_=f.yaw;
      enter(State::Prepare,f.time,"observed_low_roof");
      return SkillAction::None;
    }
    if(!e.peers_clear||!observed)return fail(e.peers_clear?"terrain_sensor_stale":"terrain_peer_clearance");

    const double along=(f.x-x_)*std::cos(yaw_)+(f.y-y_)*std::sin(yaw_);
    const double cross=-(f.x-x_)*std::sin(yaw_)+(f.y-y_)*std::cos(yaw_);
    const double yaw_error=std::remainder(f.yaw-yaw_,LowGaitPolicy::tau);
    if(std::abs(cross)>.20||std::abs(yaw_error)>.35||!f.upright(.35))
      return fail("terrain_alignment");
    if(view.wall<.28)return fail("terrain_new_obstacle");
    if(state_==State::Prepare){
      if(e.fore||e.aft)return fail("terrain_entered_before_lower");
      if(f.still()&&f.feet==15){
        enter(State::Lower,f.time,"terrain_four_feet");
        return SkillAction::Lower;
      }
      if(f.time-since_>2.4)return fail("terrain_entry_support");
      return SkillAction::None;
    }
    if(state_==State::Lower){
      if(e.fore||e.aft)return fail("terrain_lower_obstructed");
      if(motion.owner_name()=="posture"&&motion.outcome()=="complete"&&f.still()&&f.feet==15){
        target_=f.joints;
        policy_.reset();
        fore_seen_=aft_seen_=false;
        clear_at_=-1.;
        best_=along;
        last_progress_=last_support_=f.time;
        enter(State::Drive,f.time,"learned_low_gait");
      }else if(f.time-since_>4.)return fail("terrain_lower_failed");
      return SkillAction::None;
    }
    if(owns()){
      if(f.feet)last_support_=f.time;
      if(f.time-last_support_>.12||f.height<.146||f.angular_speed>5.)
        return fail("terrain_motion_guard");
      const double top=f.height+.1405*std::abs(std::sin(f.pitch))+
          .097*std::abs(std::cos(f.pitch)*std::sin(f.roll))+
          .0465*std::abs(std::cos(f.pitch)*std::cos(f.roll));
      if((e.fore||e.aft||view.roof_edge<.25)&&top>ceiling_-.007)
        return fail("terrain_roof_margin");
    }
    if(state_==State::Drive){
      fore_seen_|=e.fore;
      aft_seen_|=fore_seen_&&e.aft;
      if(aft_seen_&&!e.fore&&!e.aft){
        if(clear_at_<0.){clear_at_=f.time;clear_along_=along;}
        if(along-clear_along_>.12&&f.time-clear_at_>.24){
          origin_=target_;
          enter(State::Settle,f.time,"terrain_aft_clear");
          return SkillAction::None;
        }
      }else clear_at_=-1.;
      if(along>best_+.055){last_progress_=f.time;best_=along;}
      if(f.time-last_progress_>4.||f.time-since_>32.||(!fore_seen_&&along>1.12))
        return fail("terrain_no_progress_or_exit");
      if(policy_tick){
        try{
          target_=policy_.step(f,dq,omega,projected_gravity(f.roll,f.pitch),velocity,.17f,
              LowGaitPolicy::heading_request(yaw_error,cross),{},use_residual);
        }catch(const std::exception&){
          return fail("terrain_policy_inference");
        }
      }
      return SkillAction::None;
    }
    if(e.fore||e.aft)return fail("terrain_exit_occluded");
    if(state_==State::Settle){
      const double u=std::clamp((f.time-since_)/.55,0.,1.);
      const double w=u*u*(3.-2.*u);
      const auto neutral=LowGaitPolicy::reference(0.,0.,0.,true);
      for(size_t i=0;i<target_.size();++i)target_[i]=float(origin_[i]+w*(neutral[i]-origin_[i]));
      if(u>=1.&&f.feet==15&&f.still()){
        enter(State::Stand,f.time,"terrain_exit_supported");
        return SkillAction::Stand;
      }
      if(f.time-since_>1.9)return fail("terrain_exit_support");
    }else if(state_==State::Stand){
      if(motion.owner_name()=="posture"&&motion.outcome()=="complete"&&f.still()&&f.feet==15){
        enter(State::Handoff,f.time,"terrain_standing");
        return SkillAction::Walk;
      }
      if(f.time-since_>4.)return fail("terrain_stand_failed");
    }else if(state_==State::Handoff){
      if(motion.gait()){
        retry_at_=f.time+6.;
        votes_=0;
        enter(State::Idle,f.time,"terrain_passed");
      }else if(f.time-since_>2.2)return fail("terrain_handoff_failed");
    }
    return SkillAction::None;
  }

 private:
  enum class State { Idle, Prepare, Lower, Drive, Settle, Stand, Handoff, Blocked };
  LowGaitPolicy policy_;
  Joints target_{},origin_{};
  State state_=State::Idle;
  std::string_view reason_="monitoring";
  int votes_=0;
  bool fore_seen_=false,aft_seen_=false;
  double voted_at_=-10.,retry_at_=0.,since_=0.,x_=0.,y_=0.,yaw_=0.,ceiling_=0.;
  double clear_at_=-1.,clear_along_=0.,last_progress_=0.,last_support_=0.,best_=0.;

  void enter(State state,double time,std::string_view reason){state_=state;since_=time;reason_=reason;}
  SkillAction fail(std::string_view reason){state_=State::Blocked;reason_=reason;return SkillAction::Stop;}
};
}
