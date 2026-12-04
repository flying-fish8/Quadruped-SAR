#pragma once

#include "rl_policy.hpp"

namespace sar {

using FootVector = std::array<double,3>;

inline FootVector foot_position(const Joints& q, int leg) {
  const double hip=q[3*leg], thigh=q[3*leg+1], knee=q[3*leg+2];
  const double sign=leg%2?-1.:1.;
  const double calf=leg==0?.200:.197;
  const double down=-.211*std::cos(thigh)-calf*std::cos(thigh+knee);
  return {(leg<2?.1955:-.1955)+.211*std::sin(thigh)+calf*std::sin(thigh+knee),
          sign*(.0508+.0745*std::cos(hip))-down*std::sin(hip),
          sign*.0745*std::sin(hip)+down*std::cos(hip)};
}

inline FootVector terrain_from_body(FootVector v, double roll, double pitch) {
  const double cr=std::cos(roll),sr=std::sin(roll),cp=std::cos(pitch),sp=std::sin(pitch);
  return {cp*v[0]+sp*(sr*v[1]+cr*v[2]),cr*v[1]-sr*v[2],
          -sp*v[0]+cp*(sr*v[1]+cr*v[2])};
}

inline FootVector body_from_terrain(FootVector v, double roll, double pitch) {
  const double cr=std::cos(roll),sr=std::sin(roll),cp=std::cos(pitch),sp=std::sin(pitch);
  const double vertical=sp*v[0]+cp*v[2];
  return {cp*v[0]-sp*v[2],cr*v[1]+sr*vertical,-sr*v[1]+cr*vertical};
}

// Dimensions and joint signs come from Sduog.proto. The course MPC
// LegController uses the same geometry with different link lengths and signs.
inline void leg_target(Joints& joints, int leg, double x, double y, double z) {
  constexpr double thigh = .211, calf = .197;
  const double hip_offset = leg % 2 ? -.0745 : .0745;
  const double raw_vertical = -std::sqrt(std::max(0., y*y + z*z - hip_offset*hip_offset));
  const double knee = std::acos(std::clamp(
      (x*x + raw_vertical*raw_vertical - thigh*thigh - calf*calf)/(2*thigh*calf), -1., 1.));
  joints[3*leg] = std::atan2(y, -z) - std::atan2(hip_offset, -raw_vertical);
  joints[3*leg+1] = std::atan2(x, -raw_vertical) -
                    std::atan2(calf*std::sin(knee), thigh+calf*std::cos(knee));
  joints[3*leg+2] = knee;
}

inline Joints offset_foot_height(const Joints& joints, double offset) {
  Joints result{};
  for(int leg=0;leg<4;++leg){
    const auto foot=foot_position(joints,leg);
    leg_target(result,leg,foot[0]-(leg<2?.1955:-.1955),foot[1]-(leg%2?-.0508:.0508),
               std::clamp(foot[2]+offset,-.385,-.10));
  }
  return result;
}

inline Joints stance(double height, double shift_x = 0, double shift_y = 0, double nose_up = 0,
                     double front_left_lift = 0, double front_right_lift = 0) {
  Joints target{};
  const double c = std::cos(nose_up), s = std::sin(nose_up);
  for (int leg = 0; leg < 4; ++leg) {
    const double hip_x = leg < 2 ? .1955 : -.1955;
    const double world_x = hip_x - .012 - shift_x;
    const double world_z = -height + (leg == 0 ? front_left_lift : leg == 1 ? front_right_lift : 0.);
    leg_target(target, leg, c*world_x+s*world_z-hip_x, (leg % 2 ? -.0745 : .0745)-shift_y,
               -s*world_x+c*world_z);
  }
  return target;
}

}  // namespace sar
