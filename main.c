#pragma config OSCIOFNC = OFF // turn off the clock output so we can use pin 8 as a digital io
// #pragma config FNOSC=FRC // 8 MHz oscilator
// GOOD JOB JOEYYYYYYYYY - Elliot
#pragma config FWDTEN = OFF
#pragma config WINDIS = OFF
// enable output on pins 9 and 10
#pragma config SOSCSRC = DIG

#include "rover_sensors.h"
#include "rover_logic.h"
#include "rover_timing.h"
#include "rover_motors.h"
#include "debug.h"
#include "laser.h"
#include "rover_milestones.h"
#include "servo.h"

#define DEBUG 1
#define NORMAL 0

int main(){
    initialize_rover_timing();
    initialize_rover_sensors();
    initialize_rover_motors();
    initialize_laser();
    initialize_servo();
    initialize_debug();


    unsigned short mode = NORMAL;
    // set_active_photodiode(LASER_PHOTODIODE);
    // float angle = 0;
    // unsigned short counting_up = TRUE;
    // while(1){
    //     if(counting_up){
    //         angle += 10;
    //     } else {
    //         angle -= 10;
    //     }

    //     if(angle >= 180){
    //         counting_up = FALSE;
    //         angle = 180;
    //     } else if (angle <= 0){
    //         counting_up = TRUE;
    //         angle = 0;
    //     }

    //     set_servo_angle(angle);
    //     wait_for_input();
    //     while(DEBUG_BUTTON_PRESSED){}
    // }
    // return 0;
    // while(1){set_debug_led_state(SENSOR_IR_ANTENNA_VOLTAGE > 0.75f);}
    // return 0;
    if(DEBUG_BUTTON_PRESSED){
        mode = DEBUG;
        // debug_proximity_sensors();
        set_servo_angle(85);
        while(DEBUG_BUTTON_PRESSED){}
        while(!DEBUG_BUTTON_PRESSED){ set_debug_led_state(SENSOR_IR_SAMPLE_VOLTAGE > 0.75f); }
        debug_proximity_sensors_individually();
        debug_qrd_sensors();
        set_servo_angle(10);
        // wait_for_input();
        // rover_turn_degrees(90, 0.25f, 0, CLOCKWISE);
        // rover_turn_degrees(90, 0.25f, 0, COUNTERCLOCKWISE);
    }
    
    initialize_rover_logic();
    if(mode == DEBUG){
        state = state_initial;
    }
    enable_debug_led();
    wait_for_input();
    disable_debug_led();
    while(1){   
        // state_canyon_complex();
        rover_logic_run();
    }
    
    return 0;
}