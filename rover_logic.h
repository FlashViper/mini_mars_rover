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
#define SERVO_RESTING_ANGLE 10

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
void state_canyon_new_and_refined();
void state_look_for_lander();
void state_enter_lander();
void state_antenna_seek();

void switch_to_final_stretch();
void state_find_line();
void state_panic();
void state_final();
void enter_canyon();
void exit_canyon_mode();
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
    set_servo_angle(SERVO_RESTING_ANGLE);
    state = state_initial;
    // state = state_follow_line;
    set_active_photodiode(SAMPLE_PHOTODIODE);
    disable_laser();

    jump_start_motors(30);
    set_pwm_1_duty_cycle(0);
    set_pwm_2_duty_cycle(0);
    
    WAIT(32000)
    WAIT(32000)
    WAIT(32000)
    WAIT(32000)
    WAIT(32000)
    WAIT(32000)
    WAIT(32000)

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

    enable_debug_led();
    set_pwm_1_duty_cycle(0.5f);
    set_pwm_2_duty_cycle(0.5f);

    disable_debug_and_enable_far_qrd();
    float line_average = 0.0f;
    const float weight = 0.25f;

    while(line_average < 0.5f){
        follow_line_with_pid(&line_follower_fast_start);
        line_average = weight * line_average + (1 - weight) * FAR_LINE_SENSOR_SEEING_WHITE;
    }
    
    
    rover_set_constant_speed(line_follower_fast_start.base_speed, line_follower_fast_start.base_speed);
    
    while(is_on_line()){}
    
    disable_debug_led();
    // rover_turn_degrees(100, 0.24f, 0.0f, COUNTERCLOCKWISE);
    rover_set_constant_speed(-35.0f, 35.0f);
    while(!is_partially_on_line()){} // wait until you're on the line
    disable_far_qrd_and_enable_debug();
    state = state_follow_line;
    // while(!is_partially_on_line()){
    //     // rover_set_constant_speed(30, 30);
    // }

    // while(sensor_line_center){
    //     rover_set_constant_speed(-14, 16);
    // }

    
    // float line_average = 1.0f;
    // // float line_average = 0.0f;
    // const float weight = 0.65f;
    // enable_debug_led();
    
    
    // while(line_average > 0.1f){
    // // while(line_average < 0.5f){
    //     follow_line_with_pid(&line_follower_fast_start);
    //     line_average = weight * line_average + (1 - weight) * is_on_line();
    //     // follow_line_with_right_sensor_only(&line_follower_lander_seek);
    //     // line_average = weight * line_average + (1 - weight) * is_on_line();
    // }
    // rover_set_constant_speed(40, 40);
    // while(is_on_line()){}

    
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
    const float wall_detection_distance = 12.0f;

    // Failsafe for if the robot is about to run into something
    // It will back up and if it thinks it's in the canyon it will switch to canyon navigation
    if(wall_distance_center < 5.0f){
        rover_move_distance(5.0f, 0.3f, MOTOR_BWD);

        if(!is_on_line() && (wall_distance_left < wall_detection_distance || wall_distance_right < wall_detection_distance)) {
            enter_canyon();
        }
    }

    // Condition (2)
    if(!flag_has_sample && SENSOR_IR_SAMPLE_VOLTAGE > IR_PHOTODIODE_THRESHOLD){
        state = state_sample_collect;
        return;
    }
    
    // Condition (1)
    if(!is_on_line() && (wall_distance_left < wall_detection_distance || wall_distance_right < wall_detection_distance)){        
        enter_canyon();
        return;
    }
    

    // Condition (3)
    if(flag_has_sample && (wall_distance_left < 12.5f && wall_distance_right < 12.5f && wall_distance_center > 12) && (is_on_line())){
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
    set_servo_angle(SERVO_RESTING_ANGLE);
    WAIT(1000)
    rover_move_distance(4.25f, 0.22f, MOTOR_FWD);
    rover_turn_degrees(90, 0.1, 0, COUNTERCLOCKWISE);
    set_servo_angle(SERVO_RESTING_ANGLE);
    rover_move_distance(10.5f, 0.2f, MOTOR_BWD);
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
    set_servo_angle(SERVO_RESTING_ANGLE); // Should already be at 0 but nice to make sure
    // Sample the ball's color a few times then average it
    // just in case of sensor noise
    const int max_samples = 10;
    float average_voltage = 0;
    
    for (int i = 0; i < max_samples; i++) {
        average_voltage += BALL_IS_WHITE;
    }

    average_voltage /= max_samples;
    
    // Set a few parameters telling us which direction to turn
    // If the ball is black (default) we want to put it in the right bin
    int turn_direction = COUNTERCLOCKWISE;

    // If ball is white drop it off in the left bin instead
    if(average_voltage > 0.65f){
        turn_direction = CLOCKWISE;
    }
    
    disable_debug_led();
    set_debug_led_state(average_voltage > 0.75f);

    const float turn_angle = 50;
    const float fwd_distance = 6.5;
    // Turn to face whichever side we have decided to drop the ball into
    rover_move_distance(6.0f, 0.2f, MOTOR_FWD);
    rover_turn_degrees(turn_angle, 0.1, 0, turn_direction);
    set_servo_angle(90);
    rover_move_distance(fwd_distance, 0.2f, MOTOR_BWD);
    enable_debug_led();

    // Open the ball hatch and wait a bit to allow the ball to fall out
    WAIT(32000)
    WAIT(32000)
    WAIT(32000)
    WAIT(32000)
    WAIT(32000)
    WAIT(32000)
    WAIT(32000)
    WAIT(32000)
    WAIT(32000)
    WAIT(32000)
    WAIT(32000)
    WAIT(32000)
    
    unsigned short line_turnaround_direction = (turn_direction == COUNTERCLOCKWISE) ? 1 : -1;
    rover_move_distance(fwd_distance, 0.2f, MOTOR_FWD);
    // rover_set_constant_speed(25, 25);
    // while (!is_partially_on_line()) {}
    rover_turn_degrees(turn_angle, 0.2, 0, 1 - turn_direction);
    rover_move_distance(fwd_distance + 2, 0.2f, MOTOR_BWD);
    rover_set_constant_speed(-25, -25);
    while(!is_partially_on_line()){}
    // while (is_on_line()) {}

    // rover_move_distance(4, 0.15f, MOTOR_FWD);
    // rover_set_constant_speed(25 * line_turnaround_direction, -25 * line_turnaround_direction);
    // while(!is_partially_on_line()){}
    
    // rover_move_distance(fwd_distance, 0.2f, MOTOR_FWD);
    // rover_turn_degrees(turn_angle, 0.1, 0, 1 - turn_direction);
    // rover_move_distance(6.0, 0.2, MOTOR_BWD);

    // rover_move_distance(1.0f, 0.1f, MOTOR_FWD);
    // rover_turn_degrees(110 - turn_angle, 0.15, 0, turn_direction);
    // disable_debug_and_enable_far_qrd();
    // rover_set_constant_speed(25, 25);
    // while(!FAR_LINE_SENSOR_SEEING_WHITE){}
    // while(FAR_LINE_SENSOR_SEEING_WHITE){}
    
    // if(turn_direction == CLOCKWISE){
    //     rover_set_constant_speed(-25, 25);
    // } else {
    //     rover_set_constant_speed(25, -25);
    // }
    
    // while(!is_partially_on_line() || FAR_LINE_SENSOR_SEEING_WHITE){}
    // disable_far_qrd_and_enable_debug();

    // rover_move_distance(7.0f, 0.2f, MOTOR_FWD);
    // rover_turn_degrees(52, 0.1, 0, 1 - turn_direction);
    // rover_move_distance(5, 0.15, MOTOR_FWD);
    // unsigned short line_turnaround_direction = (turn_direction == COUNTERCLOCKWISE) ? 1 : -1;

    // rover_set_constant_speed(25 * line_turnaround_direction, -25 * line_turnaround_direction);
    // while(!is_partially_on_line()){}
    // rover_move_distance(9, 0.3f, MOTOR_FWD);

    // rover_move_distance(4.0f, 0.14f, MOTOR_FWD);
    // rover_turn_degrees(90, 0.2f, pivot, 1 - turn_direction);
    // rover_set_constant_speed(20 * line_turnaround_direction, -20 * line_turnaround_direction);
    // while(!is_partially_on_line()){}
    set_servo_angle(SERVO_RESTING_ANGLE); // reset the servo angle
    disable_debug_led();

    // Set flags so the line following state knows how the mission is going
    flag_deposited_sample = TRUE;
    flag_has_sample = FALSE;
    
    rover_set_constant_speed(25, 25);
    // Return to line following state
    state = state_follow_line;
}

void enter_canyon(){
    // rover_move_distance(7.0f, 0.15, MOTOR_FWD);
    rover_move_distance(14.0f, 0.3f, MOTOR_FWD);
    state = state_canyon_new_and_refined;
}


void state_canyon_new_and_refined() {
    disable_debug_led();
    set_active_photodiode(1000); // disable both photodiodes
    const PID pid_canyon_2 = {
        32.0f, 40.0f, 3.0f, 0.0, 1.0, 0
    };
    
    float distance_left = get_wall_distance_left();
    float distance_right = get_wall_distance_right();
    float distance_center = get_wall_distance_center();

    if(distance_center < 15.75f){
        
        unsigned short turned = TRUE;
        distance_left = 0;
        distance_right = 0;
        distance_center = 0;
        // rover_set_constant_speed(, 0);
        const int samples = 6;
        for(int i = 0; i < samples; i++){
            distance_left += get_wall_distance_left();
            distance_right += get_wall_distance_right();
            distance_center += get_wall_distance_center();
        }

        distance_left /= samples;
        distance_right /= samples;
        distance_center /= samples;        

        if(distance_center < 9.0f){
            rover_set_constant_speed(-24, -24);
            while(get_wall_distance_center() < 9.0f){}
            rover_set_constant_speed(0, 0);
        }   

        if(distance_left - distance_right > 2.0f) rover_turn_degrees(100, 0.2f, 0, COUNTERCLOCKWISE);
        else if(distance_right - distance_left > 2.0f) rover_turn_degrees(100, 0.2f, 0, CLOCKWISE);
        else {
            turned = FALSE;
            rover_move_distance(3, 0.2f, MOTOR_BWD);
        }

        if(turned){
            set_pwm_1_duty_cycle(0);
            set_pwm_2_duty_cycle(0);
            WAIT(10000)
            WAIT(10000)
            WAIT(10000)
            set_pwm_1_duty_cycle(0.5f);
            set_pwm_2_duty_cycle(0.5f);

            rover_move_distance(8, 0.3f, MOTOR_FWD);
        }
    } else {
        const float distance_threshold = 5.0f;
        float sensor_difference = absolute_value_float(distance_left - distance_right);
        
        set_debug_led_state(sensor_difference < distance_threshold);
        if(sensor_difference > distance_threshold){
            rover_set_constant_speed(pid_canyon_2.base_speed, pid_canyon_2.base_speed);
        } else {
            follow_wall_with_pid(&pid_canyon_2, 15.0f, 8.0f, 3.0f);
        }        

    }

    static float line_value_average = 0;
    const float weight = 0.9f;
    float line_value = sensor_line_left + sensor_line_center + sensor_line_right;
    line_value_average = (1 - weight) * line_value + weight * line_value_average;
    if(line_value_average > 1.9f && is_partially_on_line() && get_wall_distance_center() > 10){
        exit_canyon_mode();
    }
}


void exit_canyon_mode() {
    enable_debug_led();
    float distance_left = 0.0f;
    float distance_right = 0.0f;
    // const int samples = 16;
    // for (int i = 0; i < samples; i++) {
    //     distance_left = get_wall_distance_left();
    //     distance_right = get_wall_distance_right();
    // }

    // distance_left /= samples;
    // distance_right /= samples;
    
    float wall_direction = distance_right - distance_left;
    const float min_distance = 1.5f;
    
    
    if(wall_direction > min_distance){
        wall_direction = 1;
    } else if (wall_direction < -min_distance) {
        wall_direction = -1;
    }
    
    // Now start turning in the direction of the line (oposite direction of the canyon wall)
    // if(absolute_value_float(wall_direction) > 0.1){
    rover_set_constant_speed(29, 29);
    while(is_on_line()){}
    rover_set_constant_speed(29 * wall_direction, -29 * wall_direction);
    // }
    
    // Once two out of three sensors are on the line, we count it as on the line and start line following
    flag_canyon_navigated = TRUE;
    unsigned int counter = 0;
    while(!is_partially_on_line()) {
        counter++;
        if(counter > 4e5){
            rover_set_constant_speed(0, 0);
            return;
        }
    }

    if(get_wall_distance_center() < 10){
        rover_turn_degrees(180, 0.35f, 0, CLOCKWISE);
    }

    follow_line_with_pid(&line_follower_slow_accurate);
    set_active_photodiode(SAMPLE_PHOTODIODE);
    state = state_follow_line;
}


void switch_to_final_stretch() {
    // while(sensor_line_center){
    //     rover_set_constant_speed(23, 28);
    // }

    // jump_start_motors(25);
    disable_debug_and_enable_far_qrd();
    state = state_look_for_lander;
}

// once all tasks have been completed, the robot knows the lander is coming right up
// we switch to a special version of the line following algorithm designed only to use the right two qrd sensors
// then we use the left to detect the fork in the road
// in the future we might want to track the distance we've traveled on average and use that to count the number of tiles
// that we've probably traveled, then use that as another metric for switching to this state
void state_look_for_lander() {
    unsigned int counter = 0;
    unsigned short led_on = FALSE;
    counter ++;

    if(counter > 3500){
        set_debug_led_state(led_on);
        led_on = 1 - led_on;
        counter = 0;
    }

    const float weight = 0.65f;
    static float far_qrd_average = 0.0f;

    while(far_qrd_average < 0.5f){
        follow_line_with_pid(&line_follower_slow_accurate);
        far_qrd_average = (1 - weight) * FAR_LINE_SENSOR_SEEING_WHITE + weight * far_qrd_average;
    }

    disable_far_qrd_and_enable_debug();
    state = state_enter_lander;

    // if(sensor_line_left && sensor_line_right) enable_debug_led();

    // follow_line_with_right_sensor_only(&line_follower_lander_seek);
    // if(sensor_line_left){
    //     rover_set_constant_speed(line_follower_lander_seek.base_speed, line_follower_lander_seek.base_speed);
    //     WAIT(15000)
    //     WAIT(15000)
    //     WAIT(15000)
    //     // while(sensor_line_left){
    //     //     follow_line_with_right_sensor_only(&line_follower_lander_seek);
    //     // }
    //     if(!sensor_line_right && !sensor_line_center) {
    //         float direction = 1;
    //         if(sensor_line_center) direction *= -1;
    //         rover_set_constant_speed(direction * line_follower_lander_seek.base_speed, direction * -line_follower_lander_seek.base_speed * 0.75f);
    //         while(!sensor_line_right || sensor_line_left){}
    //     } else {
    //         state = state_enter_lander;
    //         return;// TRUE;
    //     }
    // }
}

void state_enter_lander(){
    enable_debug_led();
    // if(sensor_line_left){
    //     rover_set_constant_speed(25, 25);
    //     while(sensor_line_left){}
    // }
    // rover_move_distance(4.0f, 0.13f, MOTOR_FWD);
    // rover_set_constant_speed(-25, 25);
    // while(is_on_line()){}
    // while(!is_partially_on_line()){}
    // rover_turn_degrees(90, 0.1f, 0.0f, COUNTERCLOCKWISE);

    // static PID line_follower_in_reverse = line_follower_slow_accurate;
    // line_follower_in_reverse.base_speed *= -1; // make sure we're following it in reverse since we're backing in :)

    rover_move_distance(4.0f, 0.2f, MOTOR_FWD);
    rover_turn_degrees(90, 0.2f, 0, CLOCKWISE);
    rover_move_distance(22.0f, 0.6f, MOTOR_BWD);
    // rover_move_distance(7.5f, 0.2f, MOTOR_BWD);
    // static PID line_follower_lander_entry = {-30, 20.5f, 35.0f, 0, 1.0f, 1.5f};

    // rover_set_constant_speed(line_follower_lander_entry.base_speed, line_follower_lander_entry.base_speed);
    // while(!is_partially_on_line()){}
    // while(is_on_line()){
    //     follow_line_with_pid(&line_follower_lander_entry);
    // }

    // while(get_wall_distance_center() > 5.0f){}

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
    while(antenna_angle < 10.0f){
        antenna_angle = get_antenna_angle();
    }

    set_servo_angle(antenna_angle);
    WAIT(32000)
    WAIT(32000)
    WAIT(32000)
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
    const float base_angle = 5.0f;
    const float max_angle = 85;
    const int samples_per_angle = 100;
    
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