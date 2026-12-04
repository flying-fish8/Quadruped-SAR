#pragma once

#include "legged_skills.hpp"
#include "navigation.hpp"

namespace sar {

struct RecoveryEvidence {
  bool map_recent = false;
  bool open_ground = false;
  bool peers_clear = false;

  std::string_view obstruction() const {
    if (!peers_clear) return "peer_clearance";
    if (!map_recent) return "stale_map";
    if (!open_ground) return "insufficient_clearance";
    return {};
  }
};

// Structured requests use the same actuator owner as keyboard skills.
struct SkillRequest {
  SkillAction action = SkillAction::None;
  std::string_view reason;
};

template<class InSweep>
inline bool observed_recovery_space(const Navigator& nav, XY p, double radius, InSweep in_sweep) {
  const int center = nav.cell(p);
  if (center < 0) return false;
  const int n = int(std::ceil(radius/Navigator::res));
  int known = 0, total = 0;
  for (int dy = -n; dy <= n; ++dy) for (int dx = -n; dx <= n; ++dx) {
    if (!in_sweep(dx*Navigator::res,dy*Navigator::res)) continue;
    const int x = center%Navigator::nx+dx, y = center/Navigator::nx+dy;
    if (x<0 || y<0 || x>=Navigator::nx || y>=Navigator::ny) return false;
    const int c = y*Navigator::nx+x;
    if (nav.odds[c] >= 2 || nav.terrain[c] >= Navigator::Uneven) return false;
    known += nav.odds[c] < 0;
    ++total;
  }
  return total>0&&known*5 >= total*4;
}

inline bool recovery_space(const Navigator& nav, XY p, double radius) {
  return observed_recovery_space(nav,p,radius,[&](double x,double y){return std::hypot(x,y)<=radius;});
}

inline bool side_recovery_pose(const SkillFeedback& f) {
  return std::abs(f.roll)>1.10&&std::abs(f.roll)<2.08&&std::abs(f.pitch)<.26;
}

inline bool directional_recovery_space(const Navigator& nav, XY p, const SkillFeedback& f) {
  if(!side_recovery_pose(f))return recovery_space(nav,p,.86);
  const int cell=nav.cell(p);
  if(cell<0)return false;
  const auto center=nav.centre(cell);
  const double c=std::cos(f.yaw),s=std::sin(f.yaw),direction=std::copysign(1.,f.roll);
  return observed_recovery_space(nav,p,1.07,[&](double x,double y){
    x+=center.x-p.x;
    y+=center.y-p.y;
    const double along=x*c+y*s,across=direction*(-x*s+y*c);
    // Recorded distal foot centers reach about 0.85 m. Leave margin for
    // the foot geometry, pose uncertainty and the occupancy cell radius.
    const double end=across-std::clamp(across,0.,.53);
    return std::hypot(along/.66,end/.46)<=1.;
  });
}

class AdaptiveRecovery {
 public:
  enum class State { Ready, Assessing, Righting, Warming, Stranded };

  State state() const { return state_; }
  std::string_view reason() const { return reason_; }
  std::string_view state_name() const {
    constexpr std::array names{"gait", "fall_assessment", "self_righting", "gait_restart", "unavailable"};
    return names[static_cast<unsigned>(state_)];
  }
  bool busy() const { return state_ != State::Ready; }
  bool unavailable() const { return state_ == State::Stranded; }

  SkillRequest step(const SkillFeedback& f, const LeggedSkills& motion, RecoveryEvidence evidence,
                    bool allow_righting=true) {
    if (state_ == State::Stranded) return {};
    if (motion.owner_name() == "emergency")
      return strand("operator_stop");
    if (state_ == State::Ready) {
      if (motion.owner_name() != "fallen") return {};
      state_ = State::Assessing;
      reason_ = "imu_fall";
      start_ = f.time;
      retried_ = false;
      still_since_ = -1.;
    }
    if (state_ == State::Assessing) {
      if (!f.still()) still_since_ = -1.;
      else if (still_since_ < 0.) still_since_ = f.time;
      if (f.time-start_ > 4.5) return strand("body_did_not_settle");
      if (still_since_ < 0. || f.time-still_since_ < .22) return {};
      if (const auto obstruction = evidence.obstruction(); !obstruction.empty()) return strand(obstruction);
      if (!allow_righting) return strand("benchmark_stop_on_fall");
      state_ = State::Righting;
      reason_ = f.upright(.55) ? "prone" :
          std::cos(f.roll)*std::cos(f.pitch)<-.68 ? "back" : "side";
      start_ = f.time;
      still_since_ = -1.;
      return {SkillAction::Recover, reason_};
    }
    if (state_ == State::Righting) {
      if (!evidence.peers_clear) return strand("peer_entered_envelope");
      if (motion.owner_name() == "posture" && motion.outcome() == "complete") {
        state_ = State::Warming;
        reason_ = "four_feet_supported";
        start_ = f.time;
        return {SkillAction::Walk, reason_};
      }
      if (f.time-start_ > 9.) return strand("righting_failed");
      const bool interrupted=motion.owner_name()=="posture" ||
          (motion.owner_name()=="fallen" && motion.outcome()!="landing_brake" && f.time-start_>.12);
      if (!interrupted) {
        still_since_=-1.;
        return {};
      }
      if (retried_) return strand("righting_failed");
      if (!f.still()) still_since_=-1.;
      else if (still_since_<0.) still_since_=f.time;
      if(still_since_>=0. && f.time-still_since_>.25){
        if(const auto obstruction=evidence.obstruction(); !obstruction.empty())return strand(obstruction);
        retried_=true;
        still_since_=-1.;
        reason_="retry_after_settle";
        return {SkillAction::Recover,reason_};
      }
      return {};
    }
    if (!evidence.peers_clear) return strand("peer_entered_envelope");
    if (motion.gait()) {
      state_ = State::Ready;
      reason_ = "replan_after_fall";
    } else if (f.time-start_ > 2.1) {
      return strand("gait_handoff_failed");
    }
    return {};
  }

 private:
  State state_ = State::Ready;
  double start_ = 0., still_since_ = -1.;
  bool retried_ = false;
  std::string_view reason_ = "monitoring";

  SkillRequest strand(std::string_view reason) {
    state_ = State::Stranded;
    reason_ = reason;
    return {SkillAction::Stop, reason};
  }
};

}  // namespace sar
