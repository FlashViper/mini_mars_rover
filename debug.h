#ifndef ROVER_DEBUG
#define ROVER_DEBUG

#include "xc.h"
#include "constants.h"
#include "rover_sensors.h"
#include "servo.h"
#include "rover_motors.h"

#define DEBUG_LED _LATB7
#define DEBUG_BUTTON_PRESSED PORTAbits.RA2

#define DEBUG_LEFT_LINE_SENSOR_SEEING_WHITE _RB15
#define DEBUG_CENTER_LINE_SENSOR_SEEING_WHITE _RB14
#define DEBUG_RIGHT_LINE_SENSOR_SEEING_WHITE _RB13

#define FAR_LINE_SENSOR_SEEING_WHITE 1 - _RB7


unsigned int debug_led_enabled = FALSE;

void initialize_debug(){
    _TRISB7 = OUTPUT;

    _ANSA2 = DIGITAL;
    _TRISA2 = INPUT;
}

void enable_debug_led(){
    debug_led_enabled = TRUE;
    DEBUG_LED = debug_led_enabled;
}

void disable_debug_led(){
    debug_led_enabled = FALSE;
    DEBUG_LED = debug_led_enabled;
}

void set_debug_led_state(unsigned short state){
    if(state) enable_debug_led();
    else disable_debug_led();
}

// void debug_qrd_sensors(){
//     disable_debug_led();
//     while(DEBUG_BUTTON_PRESSED){}

//     while(!DEBUG_BUTTON_PRESSED){
//         if(!DEBUG_LEFT_LINE_SENSOR_SEEING_WHITE){
//             enable_debug_led();
//         } else {
//             disable_debug_led();
//         }
//     }

//     while(DEBUG_BUTTON_PRESSED){}
    
//     while(!DEBUG_BUTTON_PRESSED){
//         if(!DEBUG_CENTER_LINE_SENSOR_SEEING_WHITE){
//             enable_debug_led();
//         } else {
//             disable_debug_led();
//         }
//     }
    
//     while(DEBUG_BUTTON_PRESSED){}
//     while(!DEBUG_BUTTON_PRESSED){
//         if(!DEBUG_RIGHT_LINE_SENSOR_SEEING_WHITE){
//             enable_debug_led();
//         } else {
//             disable_debug_led();
//         }
//     }

//     while(DEBUG_BUTTON_PRESSED){}
// }


void debug_proximity_sensors(){
    disable_debug_led();

    while(DEBUG_BUTTON_PRESSED){}
    
    while(!DEBUG_BUTTON_PRESSED){
        const float test_distance = 20.0f;
        if(get_wall_distance_center() < test_distance || get_wall_distance_left() < test_distance || get_wall_distance_right() < test_distance){
            enable_debug_led();
        } else {
            disable_debug_led();
        }
    }

    while(DEBUG_BUTTON_PRESSED){}
}

// void debug_proximity_sensors_individually(){
//     disable_debug_led();
//     const float test_distance = 7.0f;

//     while(DEBUG_BUTTON_PRESSED){}

//     while(!DEBUG_BUTTON_PRESSED){
//         set_debug_led_state(get_wall_distance_left() < test_distance);
//     }

//     while(DEBUG_BUTTON_PRESSED){}
    
//     while(!DEBUG_BUTTON_PRESSED){
//         set_debug_led_state(get_wall_distance_center() < test_distance);
//     }
    
//     while(DEBUG_BUTTON_PRESSED){}
//     while(!DEBUG_BUTTON_PRESSED){
//         set_debug_led_state(get_wall_distance_right() < test_distance);
//     }

//     while(DEBUG_BUTTON_PRESSED){}

// }


void disable_debug_and_enable_far_qrd(){
    _TRISB7 = INPUT;
    _TRISA2 = OUTPUT;
    _LATA2 = 1;
}

void disable_far_qrd_and_enable_debug(){
    _LATA2 = 0;
    initialize_debug();
}

void debug_far_qrd(){
    disable_debug_and_enable_far_qrd();

    while(!is_partially_on_line()){
        if(FAR_LINE_SENSOR_SEEING_WHITE){
            set_servo_angle(30);
        } else {
            set_servo_angle(0);
        }
    }

    disable_far_qrd_and_enable_debug();
    while(!DEBUG_BUTTON_PRESSED){}
    while(DEBUG_BUTTON_PRESSED){}
}

void run_system_diagnostics() {
    // while(DEBUG_BUTTON_PRESSED){}
    // while(!DEBUG_BUTTON_PRESSED){
    //     set_debug_led_state(BALL_IS_WHITE);
    // }
    // debug_far_qrd();
    // set_servo_angle(25);
    // while(DEBUG_BUTTON_PRESSED){}
    // while(!DEBUG_BUTTON_PRESSED){ set_debug_led_state(SENSOR_IR_SAMPLE_VOLTAGE > IR_PHOTODIODE_THRESHOLD); }
    // // debug_proximity_sensors_individually();
    // // debug_qrd_sensors();
    // set_servo_angle(0);
    // while(!DEBUG_BUTTON_PRESSED){}
    // for(int i = 0; i < 15000; i++){}
    // if(DEBUG_BUTTON_PRESSED){
    //     for(int i = 0; i < 10000; i++){}
    //     rover_turn_degrees(90, 0.25f, 0, CLOCKWISE);
    //     rover_turn_degrees(90, 0.25f, 0, COUNTERCLOCKWISE);
    // }

}
#endif