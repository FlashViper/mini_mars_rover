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
// #include "rover_milestones.h"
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
    disable_far_qrd_and_enable_debug();
    
    if(DEBUG_BUTTON_PRESSED){
        mode = DEBUG;
        debug_proximity_sensors();
        run_system_diagnostics();
    }
    
    initialize_rover_logic();
    if(mode == DEBUG) {
        flag_has_sample = TRUE;
        flag_collected_sample = TRUE;
        flag_canyon_navigated = TRUE;
    }
    
    enable_debug_led();
    wait_for_input();
    disable_debug_led();
    while(1){   
        rover_logic_run();
        // state_canyon_new_and_refined();
        // state_follow_line();
        // unsigned int found_place = state_look_for_lander();
        // if(found_place){
        //     state_enter_lander();
        //     state_antenna_seek();
        //     wait_for_input();
        // }
    }
    
    return 0;
}