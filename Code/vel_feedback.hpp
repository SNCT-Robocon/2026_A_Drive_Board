#ifndef VEL_FEEDBACK_HPP_
#define VEL_FEEDBACK_HPP_

#include "main.h"

#include "pid_control.hpp"


#include <cmath>
#include <algorithm>

namespace Code{

class vel_feedback{

public:
    vel_feedback() : vel_pid(1000.0f, 0.0f, 0.0f, 0.0f, 16000.0f){
        // nothing to do
    }

    stmlib_v2::pid_control vel_pid;

    void set_now_vel(int16_t _now_vel){
        now_vel = _now_vel;
    }

    void set_target_vel(float target_vel_mm){
        target_vel = (target_vel_mm / (100.0f * M_PI)) * 19.0f * 60.0f;
        // rpm = (ミリメートル毎秒 / (直径 * π)) * 減速比 * 60秒
    }

    int16_t calculate_output(){
        return static_cast<int16_t>(vel_pid.calculate_output(target_vel - static_cast<float>(now_vel)));
    }
    float target_vel = 0.0;
    int16_t now_vel = 0;


private:


};



}






#endif