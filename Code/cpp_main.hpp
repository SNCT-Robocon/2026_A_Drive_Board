#ifndef CPP_MAIN_HPP_
#define CPP_MAIN_HPP_

#include "main.h"
#include "gpio.h"
#include "tim.h"
#include "usart.h"
#include "fdcan.h"

#include "pid_control.hpp"
#include "gpio_lib.hpp"
#include "timer_it.hpp"
#include "vel_feedback.hpp"
#include "canfd_it.hpp"
#include "canclassic_it.hpp"
// #include "odom.hpp"

#include <cmath>
#include <cstdint>
#include <stdio.h>


namespace Code
{   
    void cpp_main();
    
    stmlib_v2::can_classic_comm_it can1(&hfdcan1);
    stmlib_v2::canfd_comm_it can2(&hfdcan2);
    stmlib_v2::can_classic_comm_it can3(&hfdcan3);

    stmlib_v2::HardTimer hard_timer_1kHz(&htim6);

    stmlib_v2::gpio_output led[6] = {
        stmlib_v2::gpio_output(LED0_GPIO_Port, LED0_Pin),
        stmlib_v2::gpio_output(LED1_GPIO_Port, LED1_Pin),
        stmlib_v2::gpio_output(LED2_GPIO_Port, LED2_Pin),
        stmlib_v2::gpio_output(LED3_GPIO_Port, LED3_Pin),
        stmlib_v2::gpio_output(LED4_GPIO_Port, LED4_Pin),
        stmlib_v2::gpio_output(LED5_GPIO_Port, LED5_Pin)
    };

    stmlib_v2::gpio_input dip[4] = {
        stmlib_v2::gpio_input(ID0_GPIO_Port, ID0_Pin),
        stmlib_v2::gpio_input(ID1_GPIO_Port, ID1_Pin),
        stmlib_v2::gpio_input(ID2_GPIO_Port, ID2_Pin),
        stmlib_v2::gpio_input(ID3_GPIO_Port, ID3_Pin)
    };

    vel_feedback wheel[4];

    uint32_t odom_id[3] = {0x103, 0x101, 0x100};
    int32_t odom_diff[3] = {0, 0, 0};
    int32_t pre_odom[3] = {0, 0, 0};


    float wheel0_speed;

    void get_jikki_packet(stmlib_v2::can_classic_packet &packet);

    void timer_interruption_1kHz();

}

#endif /* CPP_MAIN_HPP_ */