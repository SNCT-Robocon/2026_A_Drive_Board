#ifndef ODOM_HPP_
#define ODOM_HPP_

#include "main.h"

#include <cmath>
#include <algorithm>
#include <cstdint>
#include "canclassic_it.hpp"

namespace Code{


struct pose_2d{
    float x;
    float y;
    float yaw;
};

class odom{

public:
    odom(uint32_t id_left_, bool dir_left_, uint32_t id_right_, bool dir_right_, uint32_t id_center_, bool dir_center_, float distance_, float diameter_){

        id_left = id_left_;
        dir_left = dir_left_;
        id_right = id_right_;
        dir_right = dir_right_;
        id_center = id_center_;
        dir_center = dir_center_;
        distance = distance_;
        diameter = diameter_;

    }

    void get_can_packet(stmlib_v2::can_classic_packet &packet){

        if(packet.id == id_left){
            
        }
        
    }


private:

    uint32_t id_left;
    bool dir_left;
    uint32_t id_right;
    bool dir_right;
    uint32_t id_center;
    bool dir_center;
    float distance;
    float diameter;

    int left_diff = 0;
    int right_diff = 0;
    int center_diff = 0;

};



}






#endif