#pragma once

#include "adaptive_recovery.hpp"

namespace sar {

struct TraverseObservation {
  double step_edge=4., rise=0., roof_edge=4., overhead=0., wall=4.;
};

class TraverseLookahead {
 public:
  void add(double x, double y, double height) {
    if (x < .23 || x > 1.65 || std::abs(y)>.30) return;
    const int bin=std::clamp(int((y+.30)/.10),0,5);
    if (height > .019 && height < .041) {
      if (x<step_x_[bin]) { step_x_[bin]=x; step_z_[bin]=height; }
    }
    if (height > .018 && height < .37) {
      if (height >= .235)
        roof_x_[bin]=std::min(roof_x_[bin],x);
      else if (height >= .042)
        wall_x_[bin]=std::min(wall_x_[bin],x);
    }
    if (std::abs(height)<.013) floor_x_[bin]=std::max(floor_x_[bin],x);
    if (height >= .235 && height < .34) lowest_roof_=std::min(lowest_roof_,height);
  }

  TraverseObservation describe() const {
    TraverseObservation out;
    out.wall=*std::min_element(wall_x_.begin()+1,wall_x_.end()-1);
    if (step_x_[2]<.79 && step_x_[3]<.79 && std::abs(step_x_[2]-step_x_[3])<.16 &&
        floor_x_[2]>.25 && floor_x_[3]>.25) {
      out.step_edge=std::min(step_x_[2],step_x_[3]);
      out.rise=.5*(step_z_[2]+step_z_[3]);
    }
    if (roof_x_[1]<.85 && roof_x_[4]<.85 && std::abs(roof_x_[1]-roof_x_[4])<.20 &&
        floor_x_[1]>roof_x_[1]+.18 && floor_x_[4]>roof_x_[4]+.18 && out.wall>.78) {
      out.roof_edge=std::min(roof_x_[1],roof_x_[4]);
      out.overhead=lowest_roof_;
    }
    return out;
  }

 private:
  std::array<double,6> step_x_{4,4,4,4,4,4}, roof_x_{4,4,4,4,4,4}, wall_x_{4,4,4,4,4,4};
  std::array<double,6> step_z_{}, floor_x_{};
  double lowest_roof_=4.;
};

class TerrainTraversal {
 public:
  bool busy() const {return phase_>0 && phase_<5;}
  bool unavailable() const {return phase_==5;}
  std::string_view reason() const {return reason_;}
  std::string_view state_name() const {
    constexpr std::array names{"gait","terrain_assessment","traversing","terrain_stand","gait_restart","unavailable"};
    return names[phase_];
  }

  SkillRequest step(const SkillFeedback& f, LeggedSkills& motion, TraverseObservation view,
                    bool intent, bool peers_clear, bool roof_under, double& length) {
    if(phase_==5) return {};
    if(phase_==0){
      if(!intent || !peers_clear || !motion.gait() || !f.upright(.13)) return {};
      SkillAction detected=SkillAction::None;
      if(view.roof_edge<.79 && view.overhead>=.249 && view.overhead<=.315) detected=SkillAction::Crawl;
      else if(view.step_edge>.30 && view.step_edge<.72 && view.wall>.74) detected=SkillAction::Step;
      if(detected==SkillAction::None){candidate_=detected;votes_=0;return {};}
      if(candidate_!=detected || f.time-last_vote_>.18){candidate_=detected;votes_=0;}
      if(f.time-last_vote_<.085) return {};
      last_vote_=f.time;
      if(++votes_<3) return {};
      action_=detected;phase_=1;started_=f.time;
      reason_=action_==SkillAction::Crawl?"observed_low_roof":"observed_low_step";
      edge_=view.step_edge;rise_=view.rise;
      start_x_=f.x;start_y_=f.y;
      roof_seen_=false;exit_since_=-1.;
      return {};
    }
    if(!peers_clear) return fail("terrain_peer_clearance");
    if(phase_==1){
      if(!f.still() || f.feet!=15){
        if(f.time-started_>2.)return fail("terrain_entry_support");
        return {};
      }
      if(view.wall<.41)return fail("terrain_entry_blocked");
      if(action_==SkillAction::Step){
        edge_=view.step_edge<1.?view.step_edge:edge_;
        length=edge_+.33;
        motion.plan_traverse(length,edge_,rise_);
      }else{
        length=1.80;
        motion.plan_traverse(length);
      }
      phase_=2;started_=f.time;
      return {action_,reason_};
    }
    if(phase_==2){
      roof_seen_|=roof_under;
      const double travelled=std::hypot(f.x-start_x_,f.y-start_y_);
      if(action_==SkillAction::Crawl && roof_seen_ && !roof_under && travelled>.68){
        if(exit_since_<0.)exit_since_=f.time;
        if(f.time-exit_since_>.28)motion.plan_traverse(std::min(length,travelled-.025));
      }else exit_since_=-1.;
      if(motion.owner_name()=="posture" && motion.outcome()=="complete"){
        if(action_==SkillAction::Crawl&&(!roof_seen_||roof_under||exit_since_<0.))
          return fail("roof_exit_unconfirmed");
        phase_=3;started_=f.time;
        return {SkillAction::Stand,"terrain_clear"};
      }
      if(motion.owner_name()=="fallen" || motion.owner_name()=="posture" ||
          (motion.gait()&&f.time-started_>.1) || f.time-started_>112.)
        return fail("terrain_motion_failed");
      if(view.wall<.29)return fail("terrain_new_obstacle");
      return {};
    }
    if(phase_==3){
      if(motion.owner_name()=="posture"&&motion.outcome()=="complete"){
        phase_=4;started_=f.time;
        return {SkillAction::Walk,"terrain_supported"};
      }
      if(f.time-started_>4.)return fail("terrain_stand_failed");
      return {};
    }
    if(motion.gait()){
      phase_=0;
      reason_="terrain_passed";
      candidate_=SkillAction::None;votes_=0;
    }else if(f.time-started_>2.2)return fail("terrain_handoff_failed");
    return {};
  }

 private:
  unsigned phase_=0, votes_=0;
  SkillAction candidate_=SkillAction::None,action_=SkillAction::None;
  double started_=0.,last_vote_=-100.,edge_=0.,rise_=0.,start_x_=0.,start_y_=0.,exit_since_=-1.;
  bool roof_seen_=false;
  std::string_view reason_="monitoring";

  SkillRequest fail(std::string_view reason){
    phase_=5;reason_=reason;
    return {SkillAction::Stop,reason};
  }
};

}  // namespace sar
