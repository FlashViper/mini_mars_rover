#ifndef ROVER_LOGIC
#define ROVER_LOGIC

#include "rover_sensors.h"
#include "rover_motors.h"
#include "line_following.h"
#include "constants.h"
#include "laser.h"
#include "servo.h"
#include "debug.h"


#define COMPLEX 1
#define SIMPLE 0
#define NEW_AND_REFINED 2

#define WAIT(ticks) for(int i = 0; i < ticks; i++){}

// prigress flags (set to true when we complete part of the course)
unsigned short flag_has_sample = FALSE;
unsigned short flag_collected_sample = FALSE;
unsigned short flag_deposited_sample = FALSE;
unsigned short flag_canyon_navigated = FALSE;

void state_initial();
void state_follow_line();
void state_sample_collect();
void state_sample_deposit();
void state_canyon_simple();
void state_canyon_complex();
void state_canyon_new_and_refined();
void state_canyon_back_up();
void state_look_for_lander();
void state_enter_lander();
void state_antenna_seek();

void switch_to_final_stretch();
void state_find_line();
void state_panic();
void state_final();
void switch_to_canyon_mode();
float get_antenna_angle();

// the current state :)
// function is a handy type that was defined in constants.c
// we're using it in place of an enum because it's easier to read
static function state = state_initial;

// the state it will fall back to in an emergency
static function last_signifigant_state = state_follow_line;

void initialize_rover_logic(){
    // flag_collected_sample = FALSE;
    flag_collected_sample = FALSE;
    flag_has_sample = FALSE;
    flag_deposited_sample = FALSE;
    flag_canyon_navigated = FALSE;
    set_servo_angle(0);
    state = state_initial;
    // state = state_follow_line;
    set_active_photodiode(SAMPLE_PHOTODIODE);
    disable_laser();
}

void wait_for_input(){
    while(!DEBUG_BUTTON_PRESSED){
        
    }
}

void rover_logic_run(){
    state();
}

// robot's starting state
// follow the starting line until it disappears
// then turn 90 degrees to the left and start line following mode
void state_initial(){
    // follow line until you come to a crossroads
    // then turn left :)
    disable_debug_led();
    disable_laser();

    jump_start_motors(30);
    
    while(!is_partially_on_line()){
        // rover_set_constant_speed(30, 30);
    }

    enable_debug_led();
    
    float line_average = 1.0f;
    const float weight = 0.8f;


    while(line_average > 0.25f){
        follow_line_with_pid(&line_follower_fast_start);
        line_average = weight * line_average + (1 - weight) * is_on_line();
    }

    disable_debug_led();
    // rover_turn_degrees(100, 0.24f, 0.0f, COUNTERCLOCKWISE);
    rover_set_constant_speed(-14.0f, 14.0);
    while(!sensor_line_right){} // wait until you're on the line
    state = state_follow_line;
}

// the BIG BEAFY state
// this is what's running when none of the other tasks are
// see line_following.h for more details on how that works
// it dynamically switches between slower and faster PID parameters based on
// how curvy the line is (although this still has to be tuned)
void state_follow_line(){
    last_signifigant_state = state_follow_line;
    enable_debug_led();    

    // might have to move this to a timer-based interrupt, like _T5Interrupt or something
    follow_line_with_pid(&line_follower_slow_accurate);    

    // EXIT CONDITIONS:
    // (1) line disappears + see wall ahead or to side --> state_canyon
    // (2) IR sensor detects something --> state_sample_collect
    // (3) see walls to side + still sees line --> state_sample_deposit
    // (4) all other missions accomplished --> state_look_for_lander

    float wall_distance_left = get_wall_distance_left();
    float wall_distance_right = get_wall_distance_right();
    float wall_distance_center = get_wall_distance_center();
    const float wall_detection_distance = 8.0f;

    // Failsafe for if the robot is about to run into something
    // It will back up and if it thinks it's in the canyon it will switch to canyon navigation
    if(wall_distance_center < 5.0f){
        rover_move_distance(5.0f, 0.3f, MOTOR_BWD);

        if(!is_on_line() && (wall_distance_left < wall_detection_distance || wall_distance_right < wall_detection_distance)) {
            switch_to_canyon_mode();
        }
    }

    // Condition (2)
    if(!flag_has_sample && SENSOR_IR_SAMPLE_VOLTAGE > IR_PHOTODIODE_THRESHOLD){
        state = state_sample_collect;
        return;
    }
    
    // Condition (1)
    if(!is_on_line() && (wall_distance_left < wall_detection_distance || wall_distance_right < wall_detection_distance)){        
        switch_to_canyon_mode();
        return;
    }
    

    // Condition (3)
    if(flag_has_sample && (wall_distance_left < 10 && wall_distance_right < 10 && wall_distance_center > 12) && (is_on_line())){
        state = state_sample_deposit;
        return;
    }

    // Condition (4)
    if(flag_canyon_navigated && flag_collected_sample && flag_deposited_sample){
        switch_to_final_stretch();
        return;
    }

    // Finally, if none of the above conditions triggered and we still can't find the line,
    // switch states to state_find_line
    // if(!is_on_line() && absolute_value_float(speed_variance) < 2.0f){
    //     return;
    // }
}

// state for picking up the ping pong ball
// should back into the sample collector
void state_sample_collect(){
    // find the sample container using IR and center yourself
    // then push the button
    enable_debug_led();
    set_servo_angle(0.0f);
    WAIT(1000)
    rover_move_distance(5.75f, 0.25f, MOTOR_FWD);
    rover_turn_degrees(90, 0.1, 0, COUNTERCLOCKWISE);
    set_servo_angle(15.0f);
    rover_move_distance(10.5f, 0.35f, MOTOR_BWD);
    WAIT(15000)
    WAIT(15000)
    WAIT(15000)
    WAIT(15000)
    WAIT(15000)
    WAIT(15000)
    WAIT(15000)
    WAIT(15000)
    rover_set_constant_speed(30, 30);
    while(sensor_line_center + sensor_line_right + sensor_line_left < 2){}
    while(sensor_line_center + sensor_line_right + sensor_line_left > 0.1){}
    rover_set_constant_speed(20, -20);
    disable_debug_led();
    while(sensor_line_center + sensor_line_right + sensor_line_left < 2){} // wait until on line
    flag_collected_sample = TRUE;
    flag_has_sample = TRUE;
    state = state_follow_line;
}

// state for dropping off the ping pong ball
// should check what color the ball is and go from there
void state_sample_deposit(){
    // determine which box it needs to go into
    // then navegate to the box and put it in :)    
    set_servo_angle(0); // Should already be at 0 but nice to make sure
    
    // Sample the ball's color a few times then average it
    // just in case of sensor noise
    const int max_samples = 10;
    float average_voltage = 0;
    
    for (int i = 0; i < max_samples; i++) {
        average_voltage += BALL_IS_WHITE;
    }

    average_voltage /= max_samples;
    
    // If the ball is white set a few parameters telling us which direction to turn
    int turn_direction = CLOCKWISE;
    int pivot = 0;

    if(average_voltage > 0.65f){
        turn_direction = COUNTERCLOCKWISE;
        // pivot = 1;
    }
    
    disable_debug_led();
    set_debug_led_state(average_voltage > 0.75f);

    // Turn to face whichever side we have decided to drop the ball into
    rover_turn_degrees(90, 0.35f, pivot, turn_direction);
    enable_debug_led();

    // Open the ball hatch and wait a bit to allow the ball to fall out
    set_servo_angle(90);
    WAIT(15000)

    // Turn back (this should put us back on the line)
    rover_turn_degrees(90, 0.35f, pivot, 1 - turn_direction);
    set_servo_angle(0); // reset the servo angle
    disable_debug_led();

    // Set flags so the line following state knows how the mission is going
    flag_deposited_sample = TRUE;
    flag_has_sample = FALSE;
    
    // Return to line following state
    state = state_follow_line;
}

void switch_to_canyon_mode(){
    const unsigned short canyon_mode = NEW_AND_REFINED;
    switch(canyon_mode){
        // case COMPLEX: 
        //     state = state_canyon_complex;
        //     break;
        
        case NEW_AND_REFINED:
            // rover_move_distance(7.0f, 0.15, MOTOR_FWD);
            rover_move_distance(14.0f, 0.3f, MOTOR_FWD);
            state = state_canyon_new_and_refined;
            break;
        
        // default:
        //     rover_move_distance(12.0f, 0.34f, MOTOR_FWD);
        //     state = state_canyon_simple;
        //     break;
    }
}

void exit_canyon_mode() {
    flag_canyon_navigated = TRUE;
    enable_debug_led();
    float wall_direction = get_wall_distance_right() - get_wall_distance_left();
    
    const float min_distance = 5.0f;
    unsigned short flag_needs_angle_correction = FALSE;

    if(wall_direction > min_distance){
        rover_set_constant_speed(28, 20);
        flag_needs_angle_correction = TRUE;  
    } else if (wall_direction < min_distance) {
        rover_set_constant_speed(20, 28);
        flag_needs_angle_correction = TRUE;
    }

    if(flag_needs_angle_correction){
        // Move forward until we leave the line
        while(is_on_line()){}

        // Now start turning in the direction of the line (oposite direction of the canyon wall)
        rover_set_constant_speed(28 * wall_direction, -28 * wall_direction);

        // Once two out of three sensors are on the line, we count it as on the line and start line following
        while(!is_partially_on_line()) {}
    }

    rover_set_constant_speed(line_follower_fast_reckless.base_speed, line_follower_fast_reckless.base_speed);
    state = state_follow_line;
}

// // state for navegating the canyon
// void state_canyon_simple(){
//     const float canyon_speed = 28.0f;
//     rover_set_constant_speed(canyon_speed, canyon_speed);
    
//     float wall_direction = (clamp(get_wall_distance_right(), 0, 18) - clamp(get_wall_distance_left(), 0, 18)) / 18;
//     // about to hit a wall so let's make a decision QUICK
//     if(get_wall_distance_center() < 12.0f){ 
//         rover_set_constant_speed(0, 0);
//         if(get_wall_distance_center() < 5.0f) rover_move_distance(5, 0.2, MOTOR_BWD);
        
//         unsigned int turn_left = wall_direction < 0;
//         set_debug_led_state(turn_left);
//         rover_turn_degrees(90, 0.2f, 0.0f, (turn_left) ? COUNTERCLOCKWISE : CLOCKWISE);
//         disable_debug_led();
//     } 

//     if(is_on_line()){
//         while(is_on_line()){
//             rover_set_fwd_speed(canyon_speed);
//         }
//         rover_turn_degrees(90, 0.25f, 0.0f, (wall_direction < 0) ? COUNTERCLOCKWISE : CLOCKWISE);
//         if(get_wall_distance_center() < 7.0f){
//             rover_move_distance(5.0, 0.2f, MOTOR_BWD);
//             rover_turn_degrees(180, 0.35, 0, CLOCKWISE);
//         }
//         exit_canyon_mode();
//         return;
//     }
// }

// void state_canyon_complex(){
//     disable_debug_led();
//     const PID pid_canyon = {
//         28.0f, 15.0f, 3.0f, 0.0, 1.0, 3.0f
//     };

//     follow_wall_with_pid(&pid_canyon, 35.0f, 10, 7);
//     // set_debug_led_state(get_wall_distance_center() < 12.0f);

//     if(get_wall_distance_center() < 5.0f){
//         rover_set_constant_speed(-24, -24);
//         while(get_wall_distance_center() < 12.0f){}

//         float wall_direction = get_wall_distance_right() - get_wall_distance_left();
//         unsigned short turn_direction = wall_direction > 0 ? CLOCKWISE : COUNTERCLOCKWISE;
        
//         if(absolute_value_float(wall_direction) > 0.5){
//             rover_turn_degrees(45, 0.15, 0, turn_direction);
//             if(get_wall_distance_center() < 20.0f) rover_turn_degrees(45, 0.15, 0, turn_direction);
//         }
//     }
//     if(is_on_line()){
//         exit_canyon_mode();
//     }
// }

void state_canyon_new_and_refined() {
    set_active_photodiode(1000); // disable both photodiodes
    const PID pid_canyon_2 = {
        28.0f, 10.0f, 3.0f, 0.0, 1.0, -0.75
    };
    
    float distance_left = get_wall_distance_left();
    float distance_right = get_wall_distance_right();
    float distance_center = get_wall_distance_center();

    if(distance_center < 12.0f){
        unsigned short turned = TRUE;
        if(distance_center < 6.75f) rover_move_distance(-5.0f, 0.25f, MOTOR_BWD);
        if(distance_left - distance_right > 2.0f) rover_turn_degrees(97, 0.3f, 0, COUNTERCLOCKWISE);
        else if(distance_right - distance_left > 2.0f) rover_turn_degrees(97, 0.3f, 0, CLOCKWISE);
        else {
            turned = FALSE;
            rover_move_distance(6, 0.2f, MOTOR_BWD);
        }
        if(turned) rover_move_distance(14, 0.3f, MOTOR_FWD);
    } else {
        float sensor_difference = absolute_value_float(distance_left - distance_right);
        // set_debug_led_state(sensor_difference > 4);
        if(sensor_difference > 3.75f){
            rover_set_constant_speed(pid_canyon_2.base_speed, pid_canyon_2.base_speed);
        } else {
            follow_wall_with_pid(&pid_canyon_2, 25.0f, 8.0f, 3.0f);
        }
    }

    static float line_value_average = 0;
    const float weight = 0.9f;
    float line_value = sensor_line_left + sensor_line_center + sensor_line_right;
    line_value_average = (1 - weight) * line_value + weight * line_value_average;
    set_debug_led_state(line_value_average > 1.9f);
    if(line_value_average > 1.9f){
    // if(is_partially_on_line()){
        exit_canyon_mode();
    }
    // if(line_value_average > 0.9f){
    //     line_value_average = 0;
    //     state = state_follow_line;
    // }
}

void state_canyon_back_up(){
    // rover_set_constant_speed(0, 0);
    rover_move_distance(18.0f, 0.5, MOTOR_BWD);
    switch_to_canyon_mode();
}

void switch_to_final_stretch() {
    while(sensor_line_center){
        rover_set_constant_speed(23, 28);
    }

    jump_start_motors(25);
    state = state_look_for_lander;
}

// once all tasks have been completed, the robot knows the lander is coming right up
// we switch to a special version of the line following algorithm designed only to use the right two qrd sensors
// then we use the left to detect the fork in the road
// in the future we might want to track the distance we've traveled on average and use that to count the number of tiles
// that we've probably traveled, then use that as another metric for switching to this state
void state_look_for_lander() {
    const PID line_follower_lander_seek = {
        25.0f, 13.0f, 40.0f, 0, 1.0f, 1.0f
    };

    unsigned int counter = 0;
    unsigned short led_on = FALSE;
    counter ++;

    if(counter > 3500){
        set_debug_led_state(led_on);
        led_on = 1 - led_on;
        counter = 0;
    }

    if(sensor_line_left && sensor_line_right) enable_debug_led();

    follow_line_with_right_sensor_only(&line_follower_lander_seek);
    if(sensor_line_left){
        rover_set_constant_speed(line_follower_lander_seek.base_speed, line_follower_lander_seek.base_speed);
        WAIT(15000)
        WAIT(15000)
        WAIT(15000)
        // while(sensor_line_left){
        //     follow_line_with_right_sensor_only(&line_follower_lander_seek);
        // }
        if(!sensor_line_right && !sensor_line_center) {
            float direction = 1;
            if(sensor_line_center) direction *= -1;
            rover_set_constant_speed(direction * line_follower_lander_seek.base_speed, direction * -line_follower_lander_seek.base_speed * 0.75f);
            while(!sensor_line_center && !sensor_line_right){}
        } else {
            state = state_enter_lander;
            return;// TRUE;
        }
    }

    return;// FALSE;
}

void state_enter_lander(){
    enable_debug_led();
    if(sensor_line_left){
        rover_set_constant_speed(25, 25);
        while(sensor_line_left){}
    }
    rover_move_distance(4.0f, 0.13f, MOTOR_FWD);
    rover_set_constant_speed(-25, 25);
    while(is_on_line()){}
    while(!is_partially_on_line()){}
    // rover_turn_degrees(90, 0.1f, 0.0f, COUNTERCLOCKWISE);

    // static PID line_follower_in_reverse = line_follower_slow_accurate;
    // line_follower_in_reverse.base_speed *= -1; // make sure we're following it in reverse since we're backing in :)

    
    while(is_on_line()){
        follow_line_with_pid(&line_follower_slow_accurate);
    }

    rover_set_constant_speed(25, 25);
    while(get_wall_distance_center() > 5.0f){}

    rover_set_constant_speed(0, 0);
    state = state_antenna_seek;
}

void state_antenna_seek(){
    rover_set_constant_speed(0, 0);
    set_active_photodiode(LASER_PHOTODIODE);
    disable_laser();
    // point antenna up at the thing
    // can't be that hard right?

    float antenna_angle = 0.0f;
    while(antenna_angle < 5.0f){
        antenna_angle = get_antenna_angle();
    }

    set_servo_angle(antenna_angle);
    enable_laser();
    set_active_photodiode(SAMPLE_PHOTODIODE);
    state = state_final;
}

void state_find_line(){
    rover_set_constant_speed(-6, -6);
    initialize_timer_1(1);
    while(!flag_timer_1_elapsed){
        if(is_on_line()){
            state = last_signifigant_state;
            return;
        }
    }
    state = state_panic;
}

void state_panic(){
    rover_set_constant_speed(0.0f, 0.0f); // hit the breaks!!!
    wait_for_input(); // wait for us to move it back to the right spot
    state = last_signifigant_state;
}

void state_final(){
    // do nothing
    // or maybe do a little victory dance
    // either way, you're done!!!
}


float get_antenna_angle() {
    const float base_angle = 1.0f;
    const float max_angle = ANGLE_LIMIT;
    const int samples_per_angle = 50;
    
    float current_angle = base_angle;
    float max_voltage = 0;
    float max_voltage_angle = 0;

    for(int i = 0; i < max_angle; i++){
        set_debug_led_state(SENSOR_IR_ANTENNA_VOLTAGE > 1.4f);
        set_servo_angle(current_angle);
        float average_voltage = 0.0f;
        for(int ticks = 0; ticks < samples_per_angle; ticks++){
            average_voltage += SENSOR_IR_ANTENNA_VOLTAGE;
        }
        average_voltage /= samples_per_angle;
        if(average_voltage > max_voltage){
            max_voltage = average_voltage;
            max_voltage_angle = current_angle;
        }
        current_angle += 1.0f;
    }

    return max_voltage_angle;
}

#endif