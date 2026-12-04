#pragma once
#include <webots/motor.h>
#include <array>
#include <cmath>

namespace sar {
class RosbotDrive {
 public:
  void start(const std::array<WbDeviceTag,4>& motors){
    wheels_=motors;
    for(auto wheel:wheels_){
      wb_motor_set_position(wheel,INFINITY);
      wb_motor_set_velocity(wheel,0);
    }
  }

  void command(float forward,float turn){
    for(unsigned i=0;i<wheels_.size();++i){
      const double v=forward+(i%2?1:-1)*.135*turn;
      wb_motor_set_velocity(wheels_[i],v/.043);
    }
  }

 private:
  std::array<WbDeviceTag,4> wheels_{};
};
}
