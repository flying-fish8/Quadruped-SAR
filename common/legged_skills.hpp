#pragma once

#include "legged_kinematics.hpp"
#include <string_view>

namespace sar {

enum class SkillAction { None, Lie, Stand, Lower, Raise, Paw, Front, Recover, Roll, Rear,
                         Crawl, Step, Walk, Stop, Release };

inline constexpr std::string_view skill_name(SkillAction action) {
  constexpr std::array names{"none", "lie", "stand", "lower", "raise", "paw", "front",
                             "recover", "roll", "rear", "crawl", "step", "walk", "stop", "release"};
  return names[static_cast<unsigned>(action)];
}

inline SkillAction skill_action(std::string_view name) {
  for (unsigned i = 1; i <= static_cast<unsigned>(SkillAction::Release); ++i)
    if (skill_name(static_cast<SkillAction>(i)) == name) return static_cast<SkillAction>(i);
  return SkillAction::None;
}

struct SkillFeedback {
  double time, height, roll, pitch, angular_speed, speed;
  Joints joints;
  unsigned feet;  // Debounced force, FL / FR / RL / RR.
  double x=0., y=0., yaw=0.;
  std::array<double,4> load{};
  bool upright(double tilt = .32) const {
    return std::abs(roll) < tilt && std::abs(pitch) < tilt;
  }
  bool still() const { return angular_speed < .40 && speed < .07; }
};

class FootContacts {
 public:
  unsigned update(const std::array<double, 4>& forces) {
    for (unsigned i = 0; i < forces.size(); ++i) {
      const unsigned bit = 1u << i;
      filtered_[i] += .16*(forces[i]-filtered_[i]);
      if (filtered_[i] >= 3.5) mask_ |= bit;
      if (filtered_[i] <= 1.4) mask_ &= ~bit;
    }
    return mask_;
  }

 private:
  std::array<double, 4> filtered_{};
  unsigned mask_ = 0;
};

class LeggedSkills {
 public:
  enum class Owner { Gait, Trajectory, Posture, Handoff, Emergency, Fallen };

  std::string_view owner_name() const {
    constexpr std::array names{"gait", "trajectory", "posture", "handoff", "emergency", "fallen"};
    return names[static_cast<unsigned>(owner_)];
  }
  std::string_view action_name() const { return skill_name(action_); }
  std::string_view outcome() const { return outcome_; }
  unsigned stage() const { return stage_; }
  unsigned handoffs() const { return handoffs_; }
  const Joints& target() const { return target_; }
  bool gait() const { return owner_ == Owner::Gait; }
  bool handoff() const { return owner_ == Owner::Handoff; }
  bool compact_gait() const {
    return owner_==Owner::Trajectory && action_==SkillAction::Crawl && stage_==2;
  }
  Command compact_command(const SkillFeedback& f) const {
    if(f.time-start_<.50)return {};
    const double cross=-(f.x-traverse_x_)*std::sin(traverse_yaw_)+(f.y-traverse_y_)*std::cos(traverse_yaw_);
    const double yaw_error=std::remainder(traverse_yaw_-f.yaw,6.283185307179586);
    return {.145f,float(std::clamp(-.75*cross,-.055,.055)),
            float(std::clamp(1.25*yaw_error,-.19,.19))};
  }
  void plan_traverse(double length, double edge=0., double rise=0.) {
    travel_=std::clamp(length,.20,2.0);
    step_edge_=edge;
    step_rise_=rise;
  }
  void start_at_rest() {
    owner_ = Owner::Fallen;
    outcome_ = "awaiting_recovery";
  }
  void resume_from_supported_posture(const SkillFeedback& f) {
    owner_=Owner::Posture;
    target_=f.joints;
  }
  bool take_reset() {
    const bool reset = reset_policy_;
    reset_policy_ = false;
    return reset;
  }
  bool damping(const SkillFeedback& f) const {
    return owner_ == Owner::Fallen || (owner_ == Owner::Emergency && !f.upright(.55)) ||
           (owner_ == Owner::Trajectory && action_ == SkillAction::Recover && stage_ == 2 && coasting_) ||
           (owner_ == Owner::Trajectory && action_ == SkillAction::Roll &&
            (stage_ == 3 || (stage_ == 5 && coasting_)));
  }
  double policy_weight(double now) const { return std::clamp((now-start_)/.65, 0., 1.); }
  bool soft_landing() const {
    return owner_ == Owner::Trajectory &&
        ((action_ == SkillAction::Recover && stage_ >= 3) ||
         (action_ == SkillAction::Roll && stage_ >= 6) || traversing());
  }
  float kp() const {
    if (owner_ == Owner::Emergency) return 24.f;
    if(compact_gait())return 32.f;
    if(owner_==Owner::Trajectory&&traversing())return 54.f;
    if (soft_landing()) return 34.f;
    if (owner_ == Owner::Trajectory && (action_ == SkillAction::Recover || action_ == SkillAction::Roll))
      return 43.f;
    return 57.f;
  }
  float kd() const {
    if(compact_gait())return .8f;
    if(owner_==Owner::Trajectory&&traversing())return 1.15f;
    return soft_landing() ? .75f : 2.1f;
  }
  double torque_limit(double now) const {
    if (owner_ == Owner::Trajectory && action_ == SkillAction::Recover && stage_ == 3)
      return std::clamp(3.+5.*(now-start_),3.,9.);
    if (owner_ == Owner::Trajectory && action_ == SkillAction::Recover && stage_ == 5)
      return 12.;
    if (owner_ == Owner::Trajectory && action_ == SkillAction::Recover && stage_ == 6)
      return 9.;
    if (owner_ == Owner::Trajectory && action_ == SkillAction::Roll && stage_ == 8)
      return 9.;
    return 24.;
  }

  void update(const SkillFeedback& f, SkillAction input) {
    if (input == SkillAction::Stop) {
      if (owner_ != Owner::Emergency) {
        owner_ = Owner::Emergency;
        prone_retry_until_ = -1.;
        target_ = f.joints;
        action_ = SkillAction::Stop;
        outcome_ = "latched";
      }
      return;
    }
    if (owner_ == Owner::Emergency) {
      if (input == SkillAction::Release) {
        owner_ = f.upright(.50) ? Owner::Posture : Owner::Fallen;
        target_ = f.joints;
        action_ = SkillAction::Release;
        outcome_ = "released";
      }
      return;
    }
    const bool rolling = owner_ == Owner::Trajectory &&
        (action_ == SkillAction::Recover || action_ == SkillAction::Roll);
    const double limit = owner_!=Owner::Trajectory ? .82 : action_==SkillAction::Rear ? 1.32 :
                         traversing() ? .42 : .82;
    if (f.angular_speed <= 5.) excessive_rate_since_ = -1.;
    else if (excessive_rate_since_ < 0.) excessive_rate_since_ = f.time;
    const bool excessive=excessive_rate_since_>=0.&&f.time-excessive_rate_since_>.034;
    const bool roll_damping=owner_==Owner::Trajectory&&action_==SkillAction::Roll&&stage_==3;
    if(excessive&&owner_==Owner::Trajectory&&action_==SkillAction::Roll&&stage_==2){
      // The active push ends at the safety boundary. Stay in damping and
      // observe whether inertia brings the torso to the intended support.
      target_=f.joints;
      move(f,f.joints,.40);
      outcome_="roll_braking";
    }else if ((!rolling && !f.upright(limit)) || (excessive&&!roll_damping)) {
      if (owner_ != Owner::Fallen) {
        const bool landing = ((action_ == SkillAction::Recover && stage_ == 2) ||
                              (action_ == SkillAction::Roll && stage_ == 5)) &&
                             coasting_ && f.upright(.95);
        owner_ = Owner::Fallen;
        outcome_ = landing ? "landing_brake" : "tilt_or_rate";
        if (landing) {
          prone_retry_until_ = f.time+3.5;
          stable_since_ = -1.;
        }
      }
    }
    if (input != SkillAction::None && (f.time >= 1.0 ||
        (input == SkillAction::Recover && owner_ == Owner::Fallen && f.time >= .35)))
      request(f, input);
    if(action_==SkillAction::Roll&&(owner_==Owner::Trajectory||prone_retry_until_>=0.)){
      roll_travel_+=std::remainder(f.roll-last_roll_,6.283185307179586);
      last_roll_=f.roll;
    }
    if (owner_ == Owner::Fallen && prone_retry_until_ >= 0.) {
      if (f.time > prone_retry_until_) {
        prone_retry_until_ = -1.;
        outcome_ = "landing_timeout";
      } else if (held(f, f.upright(.35) && f.still() && f.height < .19 && f.feet, .35)) {
        prone_retry_until_ = -1.;
        owner_ = Owner::Trajectory;
        outcome_ = "retry_from_prone";
        target_ = f.joints;
        move(f, tucked(), .95);
      }
    }
    if (owner_ == Owner::Handoff) {
      if (f.time-start_ >= .65) {
        if (f.feet == 15 && f.upright(.26) && f.still()) {
          owner_ = Owner::Gait;
          outcome_ = "complete";
        } else if (f.time-start_ > 1.8) {
          owner_ = Owner::Posture;
          target_ = f.joints;
          outcome_ = "handoff_support";
        }
      }
      return;
    }
    if (owner_ != Owner::Trajectory) return;
    if (traversing() && (std::abs(std::remainder(f.yaw-traverse_yaw_,6.283185307179586))>.24 ||
        std::abs(-(f.x-traverse_x_)*std::sin(traverse_yaw_)+(f.y-traverse_y_)*std::cos(traverse_yaw_))>.19)) {
      abort(f);
      outcome_="traverse_alignment";
      return;
    }
    if(compact_gait() && travel_done(f)>=travel_){
      target_=f.joints;
      move(f,stance(foot_height()),.68);
      return;
    }
    if(action_==SkillAction::Roll && stage_==2) {
      if(std::cos(f.roll)*std::cos(f.pitch)<-.65 && roll_travel_>2.35){
        target_=f.joints;
        move(f,f.joints,.38);
        return;
      }
      destination_=roll_pivot(f.roll);
    }
    if ((action_ == SkillAction::Recover && stage_ == 1) ||
        (action_ == SkillAction::Roll && stage_ == 4))
      destination_ = back_push(direction_,f.roll);
    const bool righting_landing=(action_==SkillAction::Recover&&stage_==2)||
                                (action_==SkillAction::Roll&&stage_==5);
    if (righting_landing && !coasting_ &&
        f.upright(.84) && f.feet && (!loaded_side_||f.time-start_>.28)) {
      coasting_ = true;
      start_ = f.time;
      duration_ = .32;
      stable_since_ = -1.;
      return;
    }
    if(action_==SkillAction::Rear&&stage_==3)
      destination_=stance(.205,-.23+std::clamp(.18*(f.pitch+.95),-.04,.04),0.,1.04,.22,.22);
    const double elapsed = f.time-start_;
    const double u = std::clamp(elapsed/duration_, 0., 1.);
    const double weight = u*u*(3.-2.*u);
    if(action_==SkillAction::Recover&&stage_==5)target_=recenter_pose(weight);
    else if(action_==SkillAction::Step&&stage_>=2)target_=cartesian_between(weight);
    else for (unsigned i = 0; i < target_.size(); ++i)
      target_[i] = origin_[i] + (destination_[i]-origin_[i])*weight;
    advance(f, elapsed-duration_);
  }

 private:
  Owner owner_ = Owner::Gait;
  SkillAction action_ = SkillAction::None;
  std::string_view outcome_ = "idle";
  unsigned stage_ = 0, handoffs_ = 0;
  bool reset_policy_ = false;
  bool coasting_ = false;
  bool loaded_side_=false;
  Joints target_ = kNeutral, origin_ = kNeutral, destination_ = kNeutral;
  double start_ = 0., duration_ = 1., stable_since_ = -1.;
  double direction_ = 1.;
  double last_roll_ = 0., roll_travel_ = 0.;
  double excessive_rate_since_ = -1.;
  double prone_retry_until_ = -1.;
  bool roll_prepared_=false;
  double rear_shift_=-.09;
  std::string_view rear_result_="complete";
  std::array<FootVector,4> recovery_feet_{};
  double recovery_roll_=0., recovery_pitch_=0.;
  double travel_=.70, step_edge_=0., step_rise_=0.;
  double traverse_x_=0., traverse_y_=0., traverse_yaw_=0., stride_=.12;
  int placement_=0;
  std::array<double,4> feet_x_{}, floor_z_{};

  bool traversing() const { return action_==SkillAction::Crawl || action_==SkillAction::Step; }
  static constexpr std::array<int,4> foot_order{2,0,3,1};
  double foot_height() const { return action_==SkillAction::Crawl ? .168 : .225; }
  double travel_done(const SkillFeedback& f) const {
    return (f.x-traverse_x_)*std::cos(traverse_yaw_)+(f.y-traverse_y_)*std::sin(traverse_yaw_);
  }
  void start_traverse(const SkillFeedback& f) {
    traverse_x_=f.x;traverse_y_=f.y;traverse_yaw_=f.yaw;
    placement_=0;
    stride_=.121;
    for(int leg=0;leg<4;++leg){
      feet_x_[leg]=(leg<2?.1955:-.1955)-.012;
      floor_z_[leg]=0.;
    }
    move(f,stance(foot_height()),1.15);
  }
  Joints traverse_pose(const SkillFeedback& f, int swing, double lift, double advance) const {
    // The other three toes share load while the commanded body moves toward
    // their support triangle. Keep all toe targets in the initial heading frame.
    double center_x=0., center_y=0., center_z=0.;
    for(int leg=0;leg<4;++leg)if(leg!=swing){
      center_x+=feet_x_[leg];
      center_y+=(leg%2?-.1253:.1253);
      center_z+=floor_z_[leg];
    }
    const double count=swing<0?4.:3.;
    center_x/=count; center_y/=count; center_z/=count;
    const double cross=-(f.x-traverse_x_)*std::sin(traverse_yaw_)+(f.y-traverse_y_)*std::cos(traverse_yaw_);
    const double yaw_correction=std::clamp(.52*std::remainder(f.yaw-traverse_yaw_,6.283185307179586),-.13,.13);
    const double ca=std::cos(yaw_correction), sa=std::sin(yaw_correction);
    Joints next{};
    for(int leg=0;leg<4;++leg){
      const double y=leg%2?-.1253:.1253;
      const double x=feet_x_[leg]+(leg==swing?advance:0.)-center_x;
      const double lateral=y-center_y*1.35;
      leg_target(next,leg,ca*x-sa*lateral-(leg<2?.1955:-.1955),
                 sa*x+ca*lateral+std::clamp(.46*cross,-.045,.045)-(leg%2?-.0508:.0508),
                 floor_z_[leg]+(leg==swing?lift:0.)-center_z-foot_height());
    }
    return next;
  }

  Joints cartesian_between(double weight) const {
    Joints joints{};
    for(int leg=0;leg<4;++leg){
      const auto from=foot_position(origin_,leg),to=foot_position(destination_,leg);
      const double x=from[0]+weight*(to[0]-from[0])-(leg<2?.1955:-.1955);
      const double y=from[1]+weight*(to[1]-from[1])-(leg%2?-.0508:.0508);
      const double z=from[2]+weight*(to[2]-from[2]);
      leg_target(joints,leg,x,y,z);
    }
    return joints;
  }

  void traverse(const SkillFeedback& f, bool all_supported) {
    const int swing=foot_order[placement_%4];
    const unsigned support=15u^(1u<<swing);
    const unsigned phase=(stage_-2)%3;
    if(stage_==1 && held(f,all_supported,.14)){
      move(f,traverse_pose(f,swing,0.,0.),.64);
    }else if(stage_>1 && phase==0 && held(f,all_supported,.12)){
      move(f,traverse_pose(f,swing,action_==SkillAction::Crawl?.052:.079,stride_),.43);
    }else if(stage_>1 && phase==1 && held(f,f.feet==support&&f.upright(.30),.08)){
      feet_x_[swing]+=stride_;
      if(action_==SkillAction::Step &&
          travel_done(f)+terrain_from_body(foot_position(f.joints,swing),f.roll,f.pitch)[0]>=step_edge_-.015)
        floor_z_[swing]=step_rise_;
      move(f,traverse_pose(f,swing,0.,0.),.42);
    }else if(stage_>1 && phase==2 && held(f,all_supported,.12)){
      ++placement_;
      if(travel_done(f)>=travel_ && placement_%4==0){
        complete();
      }else if(placement_>=80 || (placement_>=12 && travel_done(f)<.05)){
        abort(f);
        outcome_="traverse_stalled";
      }else{
        move(f,traverse_pose(f,foot_order[placement_%4],0.,0.),.64);
      }
    }
  }

  void move(const SkillFeedback& f, Joints next, double duration) {
    origin_ = target_;
    destination_ = next;
    start_ = f.time;
    duration_ = duration;
    stable_since_ = -1.;
    ++stage_;
  }

  static Joints tucked(double sign = 0.) {
    Joints out{};
    for (int leg = 0; leg < 4; ++leg) {
      out[3*leg] = sign;
      out[3*leg+1] = -1.46f;
      out[3*leg+2] = 2.65f;
    }
    return out;
  }

  static Joints side_push(double direction) {
    Joints out = tucked(.12*direction);
    for (int i = direction > 0 ? 1 : 0; i < 4; i += 2) {
      out[3*i] = .95*direction;
      out[3*i+1] = -2.96;
      out[3*i+2] = 1.21;
    }
    return out;
  }

  static Joints back_push(double direction, double roll) {
    Joints out = tucked();
    const double wy = -.20*direction, wz = -.27;
    const double y = std::cos(roll)*wy + std::sin(roll)*wz;
    const double z = -std::sin(roll)*wy + std::cos(roll)*wz;
    const double hip = std::remainder(std::atan2(z,y)-std::atan2(.308,.0745*direction),
                                      6.283185307179586);
    for (int i = direction > 0 ? 0 : 1; i < 4; i += 2) {
      out[3*i] = std::clamp(hip,-1.025,1.025);
      out[3*i+1] = -3.05;
      out[3*i+2] = 1.02;
    }
    return out;
  }

  static Joints roll_pivot(double roll) {
    Joints out=tucked();
    const double y=.20*std::cos(roll)-.22*std::sin(roll);
    const double z=-.20*std::sin(roll)-.22*std::cos(roll);
    const double hip=std::remainder(std::atan2(z,y)-std::atan2(-.27,-.0745),
                                    6.283185307179586);
    for(int leg:{1,3}){
      out[3*leg]=std::clamp(hip,-1.025,1.025);
      out[3*leg+1]=-.85;
      out[3*leg+2]=1.52;
    }
    return out;
  }

  void recenter(const SkillFeedback& f) {
    recovery_roll_=f.roll;
    recovery_pitch_=f.pitch;
    for(int leg=0;leg<4;++leg)
      recovery_feet_[leg]=terrain_from_body(foot_position(f.joints,leg),f.roll,f.pitch);
    stage_=4;
    move(f,f.joints,1.7);
  }

  Joints recenter_pose(double weight) const {
    Joints out{};
    for(int leg=0;leg<4;++leg){
      auto foot=recovery_feet_[leg];
      foot[1]-=std::copysign(.078,recovery_roll_)*weight;
      foot[2]-=.075*weight;
      foot=body_from_terrain(foot,recovery_roll_*(1.-weight),recovery_pitch_*(1.-weight));
      leg_target(out,leg,foot[0]-(leg<2?.1955:-.1955),foot[1]-(leg%2?-.0508:.0508),foot[2]);
    }
    return out;
  }

  void plan_righting(const SkillFeedback& f, bool prepare) {
    stage_=0;
    direction_=std::sin(f.roll)>=0.?1.:-1.;
    if(f.upright(.55)&&!f.upright(.30)&&f.feet==15&&f.height>=.085&&f.height<.16){
      loaded_side_=true;
      stage_=1;
      move(f,side_push(direction_),.70);
    }else if(f.upright(.55)){
      stage_=2;
      move(f,tucked(),.95);
    }else if(std::cos(f.roll)*std::cos(f.pitch)<-.68){
      const bool twisted=std::abs(f.joints[0])>.75||std::abs(f.joints[3])>.75||
                         std::abs(f.joints[6])>.75||std::abs(f.joints[9])>.75;
      if(prepare&&twisted){
        stage_=5;
        move(f,balanced_back(),1.0);
      }else move(f,back_push(direction_,f.roll),.64);
    }else{
      ++stage_;
      move(f,side_push(direction_),.65);
    }
  }

  static Joints balanced_back() {
    Joints balanced{};
    for(int leg=0;leg<4;++leg){
      balanced[3*leg+1]=-1.05;
      balanced[3*leg+2]=2.10;
    }
    return balanced;
  }

  void request(const SkillFeedback& f, SkillAction input) {
    if (input == SkillAction::Release || owner_ == Owner::Trajectory || owner_ == Owner::Handoff)
      return;
    if (input == SkillAction::Recover) {
      if (!f.still()) { outcome_ = "wait_still"; return; }
      if (owner_ == Owner::Gait && f.upright() && f.height > .25) {
        outcome_ = "already_upright";
        return;
      }
    } else if (owner_ == Owner::Fallen || !f.upright() || !f.still()) {
      outcome_ = "unsafe_entry";
      return;
    }
    if (input == SkillAction::Walk) {
      if (owner_ == Owner::Gait) return;
      if (f.feet != 15 || f.height < .25 || !f.upright(.24)) {
        outcome_ = "stand_first";
        return;
      }
      action_ = input;
      owner_ = Owner::Handoff;
      outcome_ = "warming_policy";
      start_ = f.time;
      stage_ = 0;
      reset_policy_ = true;
      ++handoffs_;
      return;
    }
    if (input != SkillAction::Stand && input != SkillAction::Recover && f.feet != 15) {
      outcome_ = "need_four_feet";
      return;
    }
    const bool after_emergency=action_==SkillAction::Release;
    action_ = input;
    coasting_ = false;
    loaded_side_ = false;
    prone_retry_until_ = -1.;
    owner_ = Owner::Trajectory;
    outcome_ = "running";
    target_ = f.joints;
    stage_ = 0;
    switch (input) {
      case SkillAction::Lie: move(f, tucked(), 1.7); break;
      case SkillAction::Stand: move(f, stance(.288), 1.45); break;
      case SkillAction::Lower: move(f, stance(.217), 1.25); break;
      case SkillAction::Raise: move(f, stance(.318), 1.35); break;
      case SkillAction::Paw: move(f, stance(.265,-.065,-.055), 1.25); break;
      case SkillAction::Front: move(f, stance(.266,0,0,.24), 1.45); break;
      case SkillAction::Recover:
        plan_righting(f,!after_emergency);
        break;
      case SkillAction::Roll:
        direction_ = 1.;
        roll_prepared_=false;
        last_roll_ = f.roll;
        roll_travel_ = 0.;
        move(f, stance(.130,0,-.14), 1.1);
        break;
      case SkillAction::Rear:
        rear_shift_=-.09;
        rear_result_="complete";
        move(f, stance(.235,rear_shift_,0.,.12), 1.0);
        break;
      case SkillAction::Crawl: case SkillAction::Step: start_traverse(f); break;
      default: break;
    }
  }

  bool held(const SkillFeedback& f, bool valid, double seconds = .44) {
    if (!valid) {
      stable_since_ = -1.;
      return false;
    }
    if (stable_since_ < 0.) stable_since_ = f.time;
    return f.time-stable_since_ >= seconds;
  }

  void complete(std::string_view outcome = "complete") {
    owner_ = Owner::Posture;
    outcome_ = outcome;
  }

  void abort(const SkillFeedback& f) {
    target_ = f.joints;
    owner_ = f.upright(.50) ? Owner::Posture : Owner::Fallen;
    outcome_ = "support_timeout";
  }

  void advance(const SkillFeedback& f, double remaining) {
    if (remaining < 0.) return;
    const bool standing = f.feet == 15 && f.upright(.25) && f.still();
    switch (action_) {
      case SkillAction::Lie:
        if (held(f, f.height < .148 && f.upright(.29) && f.still())) complete();
        break;
      case SkillAction::Lower:
        if (held(f, standing && f.height < .263)) complete();
        break;
      case SkillAction::Raise:
        if (held(f, standing && f.height > .32)) complete();
        break;
      case SkillAction::Stand:
        if (held(f, standing && f.height > .268)) complete();
        break;
      case SkillAction::Front:
        if (held(f, f.feet == 15 && f.pitch < -.15 && f.pitch > -.36 &&
                    std::abs(f.roll) < .20 && f.still())) complete();
        break;
      case SkillAction::Paw:
        if (stage_ == 1 && held(f, standing, .20))
          move(f, stance(.265,-.065,-.055,0.,.110), .8);
        else if (stage_ == 2 && held(f, f.feet == 14 && f.upright(.30) && f.still(), .75))
          move(f, stance(.265,-.065,-.055), .65);
        else if (stage_ == 3 && held(f, standing, .20))
          move(f, stance(.288), 1.15);
        else if (stage_ == 4 && held(f, standing)) complete();
        break;
      case SkillAction::Recover:
        if (stage_ == 1 && std::cos(f.roll)*std::cos(f.pitch) > -.52)
          move(f, side_push(direction_), .65);
        else if (stage_ == 2 && coasting_ &&
                 held(f, f.still() && (loaded_side_ ? f.upright(.52)&&f.feet==15 : f.upright(.45)),
                      loaded_side_?.26:.16)) {
          target_ = f.joints;
          move(f, tucked(), .95);
        } else if (stage_ == 3 && held(f, f.upright(.36) && f.still(), .18))
          move(f, stance(.288), 1.60);
        else if (stage_ == 4 && held(f, standing && f.height > .267)) complete();
        else if(stage_==2 && loaded_side_ && coasting_ && remaining>1.1 && f.still()){
          target_=f.joints;
          recenter(f);
        }
        else if (stage_ == 5 && held(f, standing && f.height > .15,.25)){
          stage_=3;
          move(f,stance(.288),1.45);
        } else if(stage_==6 && held(f,f.still(),.18)){
          target_=f.joints;
          plan_righting(f,false);
        }
        break;
      case SkillAction::Roll:
        if (stage_ == 1 && f.roll > .65)
          move(f, roll_pivot(f.roll), .62);
        else if (stage_ == 3 && roll_travel_ > 2.4 &&
                 held(f,std::cos(f.roll)*std::cos(f.pitch)<-.68&&f.still(),.20)) {
          direction_ = -1.;
          target_ = f.joints;
          if(!roll_prepared_){
            roll_prepared_=true;
            stage_=7;
            move(f,balanced_back(),.95);
          }else move(f,back_push(direction_,f.roll),.64);
        } else if(stage_==8 && held(f,f.still()&&std::cos(f.roll)*std::cos(f.pitch)<-.60,.20)){
          stage_=3;
          target_=f.joints;
          move(f,back_push(direction_,f.roll),.64);
        } else if (stage_ == 4 && std::cos(f.roll)*std::cos(f.pitch)>-.52)
          move(f, side_push(direction_), .65);
        else if(stage_==5 && coasting_ && held(f,f.upright(.45)&&f.still(),.16)){
          target_=f.joints;
          move(f,tucked(),.95);
        }
        else if (stage_ == 6 && held(f, f.upright(.36) && f.still(), .18))
          move(f, stance(.288), 1.60);
        else if (stage_ == 7 && held(f, standing && f.height > .267))
          complete(roll_travel_ > 5.75 ? "complete" : "partial_roll");
        break;
      case SkillAction::Rear: {
        const double aft=f.load[2]+f.load[3], fore=f.load[0]+f.load[1];
        if(stage_==1 && held(f,f.feet==15&&f.still(),.18))
          move(f,stance(.235,rear_shift_,0.,.16),.36);
        else if(stage_==2 && held(f,(f.feet&12)==12 && aft>4.*fore && f.upright(.55),.18))
          move(f,stance(.205,-.23,0.,.95,.22,.22),.86);
        else if(stage_==2 && remaining>.30){
          if(rear_shift_>-.205 && (f.feet&12)==12){
            rear_shift_-=.028;
            --stage_;
            move(f,stance(.235,rear_shift_,0.,.19),.50);
          }else{
            rear_result_="rear_transfer_unverified";
            stage_=3;
            move(f,stance(.288),1.5);
          }
        }
        else if (stage_ == 3 && held(f, f.feet == 12 && f.pitch < -1.0 && f.still(), .60))
          move(f, stance(.288), 1.45);
        else if (stage_ == 4 && held(f, standing)) complete(rear_result_);
        break;
      }
      case SkillAction::Crawl:
        if(stage_==1 && held(f,standing,.14)){
          move(f,stance(foot_height()),90.);
          reset_policy_=true;
        }else if(stage_==3&&held(f,standing,.16))complete();
        break;
      case SkillAction::Step: traverse(f,standing); break;
      default: break;
    }
    if (owner_ == Owner::Trajectory && f.time-start_ > duration_+1.6)
      abort(f);
  }
};

}  // namespace sar
