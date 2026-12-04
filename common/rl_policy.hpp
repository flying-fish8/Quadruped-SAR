#pragma once
// Observation contract and inference for the course policy.onnx.
// Policy order: FL, FR, RL, RR; three joints (hip, thigh, calf) per leg.
#include <onnxruntime_cxx_api.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

namespace sar {
using Joints = std::array<float, 12>;
using Command = std::array<float, 3>;
inline constexpr Joints kNeutral{0, -.8f, 1.6f, 0, -.8f, 1.6f,
                                 0, -.8f, 1.6f, 0, -.8f, 1.6f};
inline constexpr int kStepMs = 2;
inline constexpr int kPolicySteps = 10;  // 50 Hz, in simulation time.

inline std::array<float, 3> projected_gravity(double roll, double pitch) {
  return {float(std::sin(pitch)), float(-std::sin(roll) * std::cos(pitch)),
          float(-std::cos(roll) * std::cos(pitch))};
}

class Policy {
 public:
  explicit Policy(const std::string& path)
      : env_(ORT_LOGGING_LEVEL_WARNING, "Quadruped-SAR"), session_(nullptr) {
    Ort::SessionOptions options;
    options.SetIntraOpNumThreads(1);
    options.SetInterOpNumThreads(1);
    options.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_ALL);
    session_ = Ort::Session(env_, path.c_str(), options);
    if (session_.GetInputCount() != 2 || session_.GetOutputCount() != 1)
      throw std::runtime_error("Expected policy with two inputs and one output");
    Ort::AllocatorWithDefaultOptions allocator;
    for (size_t i = 0; i < 2; ++i) {
      input_names_[i] = session_.GetInputNameAllocated(i, allocator).get();
      auto info = session_.GetInputTypeInfo(i);
      auto tensor = info.GetTensorTypeAndShapeInfo();
      const auto shape = tensor.GetShape();
      if (tensor.GetElementType() != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT ||
          shape.size() != 2 || (shape[0] != 1 && shape[0] != -1) || shape[1] != (i == 0 ? 45 : 900)) {
        std::string detail;
        for (auto d : shape) detail += " " + std::to_string(d);
        throw std::runtime_error("Policy input shape/type mismatch: " + input_names_[i] + detail);
      }
    }
    output_name_ = session_.GetOutputNameAllocated(0, allocator).get();
    auto output_info = session_.GetOutputTypeInfo(0);
    auto output_tensor = output_info.GetTensorTypeAndShapeInfo();
    const auto output_shape = output_tensor.GetShape();
    if (output_tensor.GetElementType() != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT ||
        output_shape.size() != 2 || (output_shape[0] != 1 && output_shape[0] != -1) || output_shape[1] != 12)
      throw std::runtime_error("Policy output shape/type mismatch");
  }

  void reset_history() {
    actions_.fill(0.f);
    initialized_ = false;
  }

  Joints step(const Joints& q, const Joints& dq, const Command& omega,
              const Command& gravity, const Command& command) {
    for (int i = 0; i < 3; ++i) {
      obs_[i] = omega[i];
      obs_[3 + i] = gravity[i];
      obs_[6 + i] = command[i];
    }
    for (int i = 0; i < 12; ++i) {
      obs_[9 + i] = q[i] - kNeutral[i];
      obs_[21 + i] = dq[i];
      obs_[33 + i] = actions_[i];
    }
    for (float x : obs_)
      if (!std::isfinite(x)) throw std::runtime_error("Nonfinite policy observation");
    if (!initialized_) {
      for (int i = 0; i < 20; ++i)
        std::copy(obs_.begin(), obs_.end(), history_.begin() + i * 45);
      initialized_ = true;
    } else {
      // Forward copy into an earlier range is safe; no Eigen aliasing.
      std::copy(history_.begin() + 45, history_.end(), history_.begin());
      std::copy(obs_.begin(), obs_.end(), history_.end() - 45);
    }
    auto memory = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
    const std::array<int64_t, 2> obs_shape{1, 45}, history_shape{1, 900};
    std::array<Ort::Value, 2> inputs{
        Ort::Value::CreateTensor<float>(memory, obs_.data(), obs_.size(), obs_shape.data(), 2),
        Ort::Value::CreateTensor<float>(memory, history_.data(), history_.size(), history_shape.data(), 2)};
    const char* names[]{input_names_[0].c_str(), input_names_[1].c_str()};
    const char* outputs[]{output_name_.c_str()};
    auto result = session_.Run(Ort::RunOptions{nullptr}, names, inputs.data(), 2, outputs, 1);
    const float* raw = result[0].GetTensorData<float>();
    Joints targets{};
    for (int i = 0; i < 12; ++i) {
      if (!std::isfinite(raw[i]) || std::abs(raw[i]) > 20)
        throw std::runtime_error("Invalid policy action");
      actions_[i] = raw[i];
      targets[i] = kNeutral[i] + .25f * raw[i];
    }
    return targets;
  }
  const std::array<float, 900>& history() const { return history_; }

 private:
  // Environment must outlive session, and tensor backing buffers outlive Run().
  Ort::Env env_;
  Ort::Session session_;
  std::array<std::string, 2> input_names_;
  std::string output_name_;
  std::array<float, 45> obs_{};
  std::array<float, 900> history_{};
  Joints actions_{};
  bool initialized_ = false;
};
}  // namespace sar
