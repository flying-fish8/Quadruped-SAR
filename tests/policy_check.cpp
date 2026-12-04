#include "rl_policy.hpp"
#include "adaptive_recovery.hpp"
#include "traverse_lookahead.hpp"
#include "rear_guide.hpp"
#include <iostream>

void require(bool condition, const char* message) {
  if (!condition) throw std::runtime_error(message);
}
int main(int argc, char** argv) {
  try {
    if (argc != 2) throw std::runtime_error("Usage: policy_check policy.onnx");
    sar::Policy a(argv[1]), b(argv[1]);
    sar::Joints zeros{};
    require(sar::projected_gravity(0, 0) == sar::Command{0, 0, -1}, "ENU gravity");
    auto rolled = sar::projected_gravity(1.5707963267948966, 0);
    require(std::abs(rolled[1] + 1) < 1e-6, "Body gravity rotation");
    double largest = 0;
    for (int step = 0; step < 100; ++step) {
      sar::Command cmd{step < 25 ? 0.f : .2f, 0, step < 50 ? 0.f : .35f};
      auto x = a.step(sar::kNeutral, zeros, {0, 0, 0}, {0, 0, -1}, cmd);
      auto y = b.step(sar::kNeutral, zeros, {0, 0, 0}, {0, 0, -1}, cmd);
      for (int i = 0; i < 12; ++i) {
        require(std::abs(x[i] - y[i]) < 1e-6, "Deterministic history/inference");
        require(std::isfinite(x[i]), "Finite output");
        largest = std::max(largest, std::abs(double(x[i] - sar::kNeutral[i])));
      }
      require(a.history()[899 - 44 + 6] == cmd[0], "Newest command in history tail");
      if (step == 0) for (int row = 0; row < 20; ++row)
        require(a.history()[row * 45 + 5] == -1, "Warm history uses actual observation");
      if (step == 25) require(a.history()[6] == 0, "History preserves older commands");
      if (step == 44) require(a.history()[6] == .2f, "History rolls after 20 samples");
    }
    a.reset_history();
    sar::Policy fresh(argv[1]);
    sar::Joints posture = sar::kNeutral;
    posture[1] -= .12f;
    const auto resumed = a.step(posture, zeros, {0, 0, 0}, {0, 0, -1}, {0, 0, 0});
    const auto initial = fresh.step(posture, zeros, {0, 0, 0}, {0, 0, -1}, {0, 0, 0});
    require(a.history() == fresh.history(), "Restart history must reflect the current posture");
    require(resumed == initial, "Pre-skill actions must not affect resumed walking");
    // Cross-check the shared PROTO model in a pitched, asymmetric pose.
    const sar::Joints rear_joints{.04f,-.84f,1.53f,-.025f,-.85f,1.60f,
                                 .063f,-1.7f,1.42f,-.07f,-1.48f,1.67f};
    const sar::SkillFeedback rear{5.,.45,.13,-.83,.4,.03,rear_joints,12};
    const double support=sar::com_ahead_of_rear(rear);
    require(std::abs(support-.14353338)<2e-5,"SDUog COM and rear foot coordinates diverged from MuJoCo");
    const auto landing=sar::guided_rear_reference(rear,.79,-1.,.22,support);
    require(std::abs(landing[1]+.99869536)<2e-5&&std::abs(landing[7]+.87874472)<2e-5&&
            std::abs(landing[11]-1.04778986)<2e-5,"Guided rear joint targets diverged from MuJoCo");
    sar::Navigator ground;
    require(!sar::recovery_space(ground,{0,0},.86),"Unknown ground cannot authorize a body sweep");
    std::fill(ground.odds.begin(),ground.odds.end(),-4);
    require(sar::recovery_space(ground,{0,0},.86),"Observed open ground authorizes assessment");
    ground.odds[ground.cell({0,.61})]=5;
    require(!sar::recovery_space(ground,{0,0},.86),"Observed wall excludes righting");
    sar::SkillFeedback side_pose{4.,.15,-1.58,0.,0.,0.,sar::kNeutral,0};
    require(sar::directional_recovery_space(ground,{0,0},side_pose),
            "Wall outside the measured side sweep blocked an otherwise visible envelope");
    side_pose.roll=1.58;
    require(!sar::directional_recovery_space(ground,{0,0},side_pose),
            "Occupied cell inside the selected roll sweep was ignored");
    sar::AdaptiveRecovery safety;
    sar::LeggedSkills controller;
    sar::SkillFeedback still{2.,.08,1.2,0.,0.,0.,sar::kNeutral,0};
    controller.start_at_rest();
    safety.step(still,controller,{true,true,false});
    still.time=2.25;
    require(safety.step(still,controller,{true,true,false}).action==sar::SkillAction::Stop &&
            safety.unavailable(), "Peer clearance blocks even an otherwise valid recovery");
    sar::TraverseLookahead roof;
    roof.add(.57,-.15,.269);roof.add(.57,.15,.269);
    roof.add(.90,-.15,0.);roof.add(.90,.15,0.);
    require(roof.describe().roof_edge<.60,"A roof requires clear observation underneath on both sides");
    roof.add(.45,0.,.16);
    require(roof.describe().roof_edge>2.,"A wall below the roof rejects crawl entry");
    bool rejected = false;
    try {
      auto bad = sar::kNeutral;
      bad[0] = std::numeric_limits<float>::quiet_NaN();
      a.step(bad, zeros, {0, 0, 0}, {0, 0, -1}, {0, 0, 0});
    } catch (const std::runtime_error&) { rejected = true; }
    require(rejected, "Nonfinite inputs must be rejected");
    std::cout << "PASS: model contract, 200 CPU inferences, gravity, history, determinism, NaN rejection.\n"
              << "Largest synthetic target offset: " << largest << " rad (not a physics test).\n";
  } catch (const std::exception& e) {
    std::cerr << "FAIL: " << e.what() << '\n';
    return 1;
  }
}
