#pragma once

#include "legged_skills.hpp"
#include <webots/display.h>
#include <webots/robot.h>
#include <webots/touch_sensor.h>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <sstream>
#include <vector>

namespace sar {

inline SkillAction skill_key(int key) {
  switch (key) {
    case '1': return SkillAction::Lie;
    case '2': return SkillAction::Stand;
    case '3': return SkillAction::Lower;
    case '4': return SkillAction::Raise;
    case '5': return SkillAction::Paw;
    case '6': return SkillAction::Front;
    case '7': return SkillAction::Recover;
    case '8': return SkillAction::Roll;
    case '9': return SkillAction::Rear;
    case 'G': return SkillAction::Walk;
    case ' ': return SkillAction::Stop;
    case 'U': return SkillAction::Release;
    default: return SkillAction::None;
  }
}

class SkillInterface {
 public:
  LeggedSkills motion;

  explicit SkillInterface(const std::string& mission_log = {}, bool interactive = true) {
    if (interactive && std::getenv("QUADRUPED_SKILL_START_RESTING")) motion.start_at_rest();
    constexpr std::array names{"touch sensor lf", "touch sensor rf", "touch sensor lh", "touch sensor rh"};
    for (unsigned i = 0; i < feet_.size(); ++i) {
      feet_[i] = wb_robot_get_device(names[i]);
      if (!feet_[i] || wb_touch_sensor_get_type(feet_[i]) != WB_TOUCH_SENSOR_FORCE3D)
        throw std::runtime_error(std::string("Missing 3-axis skill sensor: ")+names[i]);
      wb_touch_sensor_enable(feet_[i], kStepMs);
    }
    if (interactive) {
      screen_ = wb_robot_get_device("skill display");
      if(screen_&&wb_display_get_width(screen_)>=360&&wb_display_get_height(screen_)>=160){
        wb_display_set_color(screen_,0x172331);
        wb_display_fill_rectangle(screen_,0,0,wb_display_get_width(screen_),wb_display_get_height(screen_));
        wb_display_set_color(screen_,0xeef5fa);
        wb_display_draw_text(screen_,"SDUog / waiting for skill sensors",12,12);
      }else screen_=0;
    }
    const char* path = interactive ? std::getenv("QUADRUPED_SKILL_LOG") : mission_log.c_str();
    if (path && *path) {
      log_.open(path);
      if (!log_) throw std::runtime_error("Cannot open skill telemetry");
      log_ << "t,x,y,z,roll,pitch,yaw,spin,speed,feet,fl_n,fr_n,rl_n,rr_n,input,action,owner,"
              "stage,outcome,handoffs,vx_command,peak_torque";
      for (unsigned i = 0; i < 12; ++i) log_ << ",q" << i;
      for (unsigned i = 0; i < 12; ++i) log_ << ",target" << i;
      for (unsigned i = 0; i < 12; ++i) log_ << ",tau" << i;
      log_ << '\n';
    }
    if (const char* sequence = interactive ? std::getenv("QUADRUPED_SKILL_SEQUENCE") : nullptr) {
      std::istringstream input(sequence);
      double time;
      std::string name;
      while (input >> time) {
        if (!(input >> name) || !std::isfinite(time) || time < .35 ||
            (!events_.empty() && time <= events_.back().time))
          throw std::runtime_error("Invalid skill schedule");
        if (name == "forward" || name == "halt")
          events_.push_back({time, SkillAction::None, name == "forward" ? .18f : 0.f});
        else {
          const auto action = skill_action(name);
          if (action == SkillAction::None) throw std::runtime_error("Unknown skill in schedule");
          events_.push_back({time, action, -1.f});
        }
      }
      if (!input.eof()) throw std::runtime_error("Invalid skill schedule input");
    }
    if(interactive){
      std::cout << "[Skills] 1 lie, 2 stand, 3 lower, 4 raise, 5 paw, 6 chest lift, "
                   "7 recover, G gait, SPACE emergency, U release.\n";
      if(experimental_) std::cout << "[Skills] Experimental keys: 8 roll, 9 rear.\n";
      if(rear_policy_) std::cout << "[Skills] 9 learned rear balance, 2 controlled return.\n";
    }
  }

  SkillFeedback observe(double time, const double* p, const double* rpy, const double* angular,
                        const Joints& joints) {
    for (unsigned i = 0; i < feet_.size(); ++i) {
      const double* force = wb_touch_sensor_get_values(feet_[i]);
      forces_[i] = std::hypot(force[0], force[1], force[2]);
      if (!std::isfinite(forces_[i])) throw std::runtime_error("Invalid foot force");
    }
    const double speed = last_time_ >= 0. ?
        std::hypot(p[0]-last_x_,p[1]-last_y_)/(time-last_time_) : 0.;
    filtered_speed_ += .025*(speed-filtered_speed_);
    last_x_ = p[0];
    last_y_ = p[1];
    last_time_ = time;
    return {time, p[2], rpy[0], rpy[1], std::hypot(angular[0],angular[1],angular[2]),
            filtered_speed_, joints, contacts_.update(forces_),p[0],p[1],rpy[2],forces_};
  }

  SkillAction input(double time, SkillAction key, Command& command) {
    SkillAction scheduled = SkillAction::None;
    if (event_index_ < events_.size() && time >= events_[event_index_].time) {
      const Event& event = events_[event_index_++];
      scheduled = event.action;
      if (event.forward >= 0.f) forward_ = event.forward;
      if (event.action == SkillAction::Stop) forward_ = 0.f;
    }
    if (!events_.empty()) command[0] = forward_;
    const SkillAction pressed = key != last_key_ ? key : SkillAction::None;
    last_key_ = key;
    if (key == SkillAction::Stop || scheduled == SkillAction::Stop) return SkillAction::Stop;
    if (!experimental_ && (pressed == SkillAction::Roll || (pressed == SkillAction::Rear&&!rear_policy_)))
      return scheduled;
    return pressed != SkillAction::None ? pressed : scheduled;
  }

  void record(int tick, const SkillFeedback& f, const double* p, const double* rpy,
              SkillAction input, const Command& command, double torque,
              const Joints& applied_targets, const Joints& applied_torques,
              std::string_view rear_state={}) {
    if ((input != SkillAction::None && input != last_reported_input_) ||
        motion.owner_name() != last_owner_ || motion.outcome() != last_outcome_) {
      std::cout << "[Skills] t=" << f.time << " request=" << skill_name(input)
                << " action=" << motion.action_name() << " owner=" << motion.owner_name()
                << " result=" << motion.outcome() << " feet=" << f.feet << '\n';
      last_owner_ = motion.owner_name();
      last_outcome_ = motion.outcome();
    }
    const bool new_input = input != SkillAction::None && input != last_reported_input_;
    last_reported_input_ = input;
    if (screen_ && tick%50 == 0) {
      wb_display_set_color(screen_, 0x172331);
      wb_display_fill_rectangle(screen_,0,0,360,160);
      wb_display_set_color(screen_, 0xeef5fa);
      wb_display_set_font(screen_,"Arial",13,true);
      const std::string status = rear_state.empty()?std::string(motion.owner_name())+" / "+
          std::string(motion.action_name())+" / "+std::string(motion.outcome()):"Rear / "+std::string(rear_state);
      wb_display_draw_text(screen_,status.c_str(),12,12);
      wb_display_set_font(screen_,"Arial",12,false);
      wb_display_draw_text(screen_,"1 Lie   2 Stand   3 Lower   4 Raise",12,46);
      wb_display_draw_text(screen_,rear_policy_?"5 Paw  6 Chest  7 Recover  9 Rear":
                           experimental_ ? "5 Paw  6 Chest  7 Recover  8 Roll*  9 Rear*" :
                           "5 Paw   6 Chest   7 Recover",12,69);
      wb_display_draw_text(screen_,"G Gait   SPACE Emergency   U Release",12,92);
      std::string support = "Support";
      constexpr std::array label{" FL"," FR"," RL"," RR"};
      for (unsigned i = 0; i < label.size(); ++i) if (f.feet & (1u<<i)) support += label[i];
      wb_display_draw_text(screen_,support.c_str(),12,122);
    }
    if (!log_ || (tick%10 != 0 && !new_input)) return;
    log_ << f.time << ',' << p[0] << ',' << p[1] << ',' << p[2]
         << ',' << rpy[0] << ',' << rpy[1] << ',' << rpy[2] << ',' << f.angular_speed << ','
         << f.speed << ',' << f.feet;
    for (const double value : forces_) log_ << ',' << value;
    log_ << ',' << skill_name(input) << ',' << motion.action_name() << ',' << motion.owner_name()
         << ',' << motion.stage() << ',' << motion.outcome() << ',' << motion.handoffs()
         << ',' << command[0] << ',' << torque;
    for (float joint : f.joints) log_ << ',' << joint;
    for (float target : applied_targets) log_ << ',' << target;
    for (float effort : applied_torques) log_ << ',' << effort;
    log_ << '\n';
    if (tick%50 == 0) log_.flush();
  }

 private:
  struct Event { double time; SkillAction action; float forward; };
  std::vector<Event> events_;
  std::size_t event_index_ = 0;
  float forward_ = 0.f;
  SkillAction last_key_ = SkillAction::None, last_reported_input_ = SkillAction::None;
  const bool experimental_ = std::getenv("QUADRUPED_SKILL_EXPERIMENTAL") != nullptr;
  const bool rear_policy_ = std::getenv("QUADRUPED_REAR_POLICY") != nullptr;
  std::array<WbDeviceTag, 4> feet_{};
  WbDeviceTag screen_ = 0;
  FootContacts contacts_;
  std::array<double, 4> forces_{};
  std::ofstream log_;
  double last_time_ = -1., last_x_ = 0., last_y_ = 0., filtered_speed_ = 0.;
  std::string_view last_owner_, last_outcome_;
};

}  // namespace sar
