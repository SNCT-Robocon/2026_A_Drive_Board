#include "cpp_main.hpp"
#include "canclassic_it.hpp"
#include "canfd_it.hpp"
#include "stm32g4xx_hal.h"
#include <cstddef>
#include <cstdint>
#include <cstring>





void default_fn(void){
    Code::cpp_main();
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim){
    if(htim == Code::hard_timer_1kHz.get_handle()){
        Code::hard_timer_1kHz.handle_callback();
    }
}

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs){
	if(hfdcan == Code::can1.get_handle()){
        Code::can1.rx_it_handler();
        Code::led[3].set_state(0);
	}
    if(hfdcan == Code::can2.get_handle()){
        Code::can2.rx_it_handler();
        Code::led[4].set_state(0);
	}
    if(hfdcan == Code::can3.get_handle()){
        Code::can3.rx_it_handler();
        Code::led[5].set_state(0);
    }
}

void HAL_FDCAN_TxBufferCompleteCallback(FDCAN_HandleTypeDef *hfdcan, uint32_t BufferIndexes){
	if(hfdcan == Code::can1.get_handle()){
        Code::can1.tx_it_handler();
        Code::led[3].set_state(0);
	}
    if(hfdcan == Code::can2.get_handle()){
        Code::can2.tx_it_handler();
        Code::led[4].set_state(0);
	}
    if(hfdcan == Code::can3.get_handle()){
        Code::can3.tx_it_handler();
        Code::led[5].set_state(0);
    }
}

void HAL_FDCAN_ErrorStatusCallback(FDCAN_HandleTypeDef *hfdcan, uint32_t ErrorStatusITs) {
    if(hfdcan == Code::can1.get_handle()){
        if ((ErrorStatusITs & FDCAN_IT_BUS_OFF) != RESET){
            Code::can1.clear_bus_off();
            Code::led[3].set_state(1);
            Code::wheel[0].vel_pid.reset();
            Code::wheel[1].vel_pid.reset();
            Code::wheel[2].vel_pid.reset();
            Code::wheel[3].vel_pid.reset();
        }
    }
    else if(hfdcan == Code::can2.get_handle()){
        if ((ErrorStatusITs & FDCAN_IT_BUS_OFF) != RESET){
            Code::can2.clear_bus_off();
            Code::led[4].set_state(1);
        }
    }
    else if(hfdcan == Code::can3.get_handle()){
        if ((ErrorStatusITs & FDCAN_IT_BUS_OFF) != RESET){
            Code::can3.clear_bus_off();
            Code::led[5].set_state(1);
        }
    }
}








namespace Code{

    void cpp_main(){

        printf("init started\r\n");

        led[0].set_state(1);
        led[1].set_state(1);
        led[2].set_state(1);

        can1.start();
        can2.start();
        can3.start();

        HAL_Delay(100);

        wheel[0].vel_pid.set_gain(0.0, 0.0, 0.0);
        wheel[1].vel_pid.set_gain(0.0, 0.0, 0.0);
        wheel[2].vel_pid.set_gain(0.0, 0.0, 0.0);
        wheel[3].vel_pid.set_gain(0.0, 0.0, 0.0);

        wheel[0].vel_pid.set_gain(0.1 * 100.0, 0.3 * 1000, 0.0);
        wheel[1].vel_pid.set_gain(0.1 * 100.0, 0.3 * 1000, 0.0);
        wheel[2].vel_pid.set_gain(0.1 * 100.0, 0.3 * 1000, 0.0);
        wheel[3].vel_pid.set_gain(0.1 * 100.0, 0.3 * 1000, 0.0);


        bool jikki_initialize_flag[3] = {false, false, false};

        while(!(jikki_initialize_flag[0] && jikki_initialize_flag[1] && jikki_initialize_flag[2])){

            while(0 < can3.get_rx_busy_level()){

                stmlib_v2::can_classic_packet rxpacket;
                can3.rx(rxpacket);
                for(size_t i = 0; i < 3; i++){
                    if(rxpacket.id == odom_id[i]){
                        pre_odom[i] = (rxpacket.data[0] << 8 | rxpacket.data[1]);
                        jikki_initialize_flag[i] = true;
                    }
                }

            }

            HAL_Delay(1);

        }

        led[0].set_state(1);
        led[1].set_state(0);
        led[2].set_state(0);


        hard_timer_1kHz.set_callback(timer_interruption_1kHz);
        hard_timer_1kHz.start();

        printf("init finished\r\n");


        while(true){

            // HAL_Delay(100);
            // printf("wheel0_speed: %f\r\n", wheel0_speed);
        
        }        
    }

    void timer_interruption_1kHz(){


        while(0 < can1.get_rx_busy_level()){

            stmlib_v2::can_classic_packet rxpacket;
            can1.rx(rxpacket);
            if(rxpacket.id == 0x201){
                wheel[0].set_now_vel(static_cast<int16_t>(rxpacket.data[2] << 8 | rxpacket.data[3]));
            }
            else if(rxpacket.id == 0x202){
                wheel[1].set_now_vel(static_cast<int16_t>(rxpacket.data[2] << 8 | rxpacket.data[3]));
            }
            else if(rxpacket.id == 0x203){
                wheel[2].set_now_vel(static_cast<int16_t>(rxpacket.data[2] << 8 | rxpacket.data[3]));                
            }
            else if(rxpacket.id == 0x204){
                wheel[3].set_now_vel(static_cast<int16_t>(rxpacket.data[2] << 8 | rxpacket.data[3]));
            }

        }

        while(0 < can3.get_rx_busy_level()){

            stmlib_v2::can_classic_packet rxpacket;
            can3.rx(rxpacket);
            get_jikki_packet(rxpacket);

        }

        while(0 < can2.get_rx_busy_level()){
            
            stmlib_v2::canfd_packet rxpacket;
            can2.rx(rxpacket);
            if(rxpacket.id == 0x104){
                float speed_mm[4];

                memcpy(&speed_mm[0], &rxpacket.data[0], 4);
                memcpy(&speed_mm[1], &rxpacket.data[4], 4);
                memcpy(&speed_mm[2], &rxpacket.data[8], 4);
                memcpy(&speed_mm[3], &rxpacket.data[12], 4);

                wheel[0].set_target_vel(speed_mm[0]);
                wheel[1].set_target_vel(speed_mm[1]);
                wheel[2].set_target_vel(speed_mm[2]);
                wheel[3].set_target_vel(speed_mm[3]);

                wheel0_speed = speed_mm[0];

            }


            else if(rxpacket.id == 0x300){

                float kp, ki, kd;
                memcpy(&kp, &rxpacket.data[0], 4);
                memcpy(&ki, &rxpacket.data[4], 4);
                memcpy(&kd, &rxpacket.data[8], 4);

                wheel[0].vel_pid.reset();
                wheel[1].vel_pid.reset();
                wheel[2].vel_pid.reset();
                wheel[3].vel_pid.reset();
                wheel[0].vel_pid.set_gain(kp, ki, kd);
                wheel[1].vel_pid.set_gain(kp, ki, kd);
                wheel[2].vel_pid.set_gain(kp, ki, kd);
                wheel[3].vel_pid.set_gain(kp, ki, kd);
            }
            else if(rxpacket.id == 0x301){

                float kp, ki, kd;
                memcpy(&kp, &rxpacket.data[0], 4);
                memcpy(&ki, &rxpacket.data[4], 4);
                memcpy(&kd, &rxpacket.data[8], 4);

                wheel[0].vel_pid.reset();
                wheel[0].vel_pid.set_gain(kp, ki, kd);
            }
            else if(rxpacket.id == 0x302){

                float kp, ki, kd;
                memcpy(&kp, &rxpacket.data[0], 4);
                memcpy(&ki, &rxpacket.data[4], 4);
                memcpy(&kd, &rxpacket.data[8], 4);

                wheel[1].vel_pid.reset();
                wheel[1].vel_pid.set_gain(kp, ki, kd);
            }
            else if(rxpacket.id == 0x303){

                float kp, ki, kd;
                memcpy(&kp, &rxpacket.data[0], 4);
                memcpy(&ki, &rxpacket.data[4], 4);
                memcpy(&kd, &rxpacket.data[8], 4);

                wheel[2].vel_pid.reset();
                wheel[2].vel_pid.set_gain(kp, ki, kd);
            }
            else if(rxpacket.id == 0x304){

                float kp, ki, kd;
                memcpy(&kp, &rxpacket.data[0], 4);
                memcpy(&ki, &rxpacket.data[4], 4);
                memcpy(&kd, &rxpacket.data[8], 4);

                wheel[3].vel_pid.reset();
                wheel[3].vel_pid.set_gain(kp, ki, kd);
            }

            // レイテンシー測定用
            else if(rxpacket.id == 0x100){
                stmlib_v2::canfd_packet txpacket;
                txpacket.id = 0x101;
                memset(txpacket.data, 0, sizeof(txpacket.data));
                can2.write(txpacket);
            }

        }
        int16_t target_cur[4];
        target_cur[0] = static_cast<int16_t>(wheel[0].calculate_output());
        target_cur[1] = static_cast<int16_t>(wheel[1].calculate_output());
        target_cur[2] = static_cast<int16_t>(wheel[2].calculate_output());
        target_cur[3] = static_cast<int16_t>(wheel[3].calculate_output());

        stmlib_v2::can_classic_packet m3508_packet;
        m3508_packet.is_ext = false;
        m3508_packet.id = 0x200;
        m3508_packet.data[0] = static_cast<uint16_t>(target_cur[0]) >> 8;
        m3508_packet.data[1] = static_cast<uint16_t>(target_cur[0]) & 0x00ff;
        m3508_packet.data[2] = static_cast<uint16_t>(target_cur[1]) >> 8;
        m3508_packet.data[3] = static_cast<uint16_t>(target_cur[1]) & 0x00ff;
        m3508_packet.data[4] = static_cast<uint16_t>(target_cur[2]) >> 8;
        m3508_packet.data[5] = static_cast<uint16_t>(target_cur[2]) & 0x00ff;
        m3508_packet.data[6] = static_cast<uint16_t>(target_cur[3]) >> 8;
        m3508_packet.data[7] = static_cast<uint16_t>(target_cur[3]) & 0x00ff;
        can1.write(m3508_packet);





        // pid tool 
        static size_t hz100 = 0;

        hz100 ++;

        if(hz100 == 10){

            hz100 = 0;

            stmlib_v2::canfd_packet odom = {};
            odom.id = 0x016;
            memcpy(&odom.data[0], &odom_diff[0], 4);
            memcpy(&odom.data[4], &odom_diff[1], 4);
            memcpy(&odom.data[8], &odom_diff[2], 4);
            can2.write(odom);

            odom_diff[0] = 0;
            odom_diff[1] = 0;
            odom_diff[2] = 0;

            if(dip[0].get_state() == 1){

                float now = static_cast<float>(wheel[0].now_vel);
                float current = static_cast<float>(target_cur[0]);

                stmlib_v2::canfd_packet tuner_packet;
                tuner_packet.id = 0x311;
                memset(tuner_packet.data, 0, sizeof(tuner_packet.data));
                memcpy(&tuner_packet.data[0], &wheel[0].target_vel, 4);
                memcpy(&tuner_packet.data[4], &now, 4);
                memcpy(&tuner_packet.data[8], &current, 4);

                can2.write(tuner_packet);

            }
            if(dip[1].get_state() == 1){

                float now = static_cast<float>(wheel[1].now_vel);
                float current = static_cast<float>(target_cur[1]);

                stmlib_v2::canfd_packet tuner_packet;
                tuner_packet.id = 0x312;
                memset(tuner_packet.data, 0, sizeof(tuner_packet.data));
                memcpy(&tuner_packet.data[0], &wheel[1].target_vel, 4);
                memcpy(&tuner_packet.data[4], &now, 4);
                memcpy(&tuner_packet.data[8], &current, 4);

                can2.write(tuner_packet);

            }
            if(dip[2].get_state() == 1){

                float now = static_cast<float>(wheel[2].now_vel);
                float current = static_cast<float>(target_cur[2]);

                stmlib_v2::canfd_packet tuner_packet;
                tuner_packet.id = 0x313;
                memset(tuner_packet.data, 0, sizeof(tuner_packet.data));
                memcpy(&tuner_packet.data[0], &wheel[2].target_vel, 4);
                memcpy(&tuner_packet.data[4], &now, 4);
                memcpy(&tuner_packet.data[8], &current, 4);

                
                can2.write(tuner_packet);

            }
            if(dip[3].get_state() == 1){

                float now = static_cast<float>(wheel[3].now_vel);
                float current = static_cast<float>(target_cur[3]);

                stmlib_v2::canfd_packet tuner_packet;
                tuner_packet.id = 0x314;
                memset(tuner_packet.data, 0, sizeof(tuner_packet.data));
                memcpy(&tuner_packet.data[0], &wheel[3].target_vel, 4);
                memcpy(&tuner_packet.data[4], &now, 4);
                memcpy(&tuner_packet.data[8], &current, 4);

                can2.write(tuner_packet);
            }

        }

    }

    void get_jikki_packet(stmlib_v2::can_classic_packet &packet){
        for(size_t i = 0; i < 3; i++){
            if(packet.id == odom_id[i]){
                int32_t diff = (packet.data[0] << 8 | packet.data[1]) - pre_odom[i];
                pre_odom[i] = (packet.data[0] << 8 | packet.data[1]);
                if(2048 < diff){
                    diff -= 4096;
                }
                if(diff < -2048){
                    diff += 4096;
                }
                odom_diff[i] += diff;
            }

        }
    }

}