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

unsigned short flag_ready_for_lander = FALSE;

// We can declare all of our functions before writing them so that
// they can all reference each other without having to come before
// or after any of the others.

void state_initial();
void state_follow_line();
void state_sample_collect();
void state_sample_deposit();
void state_canyon_new_and_refined();
void state_look_for_lander();
void state_enter_lander();
void state_antenna_seek();

void switch_to_final_stretch();
void return_to_line_following();
void state_find_line();
void state_panic();
void state_final();
void enter_canyon();
void canyon_turn();
void exit_canyon_mode();
float get_antenna_angle();


// the current state :)
// function is a handy type that was defined in constants.c
// we're using it in place of an enum because it's easier to read
static function state = state_initial;


// Handy function that stalls the robot until you press the debug button
void wait_for_input(){
    while(!DEBUG_BUTTON_PRESSED){
        
    }
}

// We run this before we enable pressing the button to start the rover
// It initializes a bunch of different flags so that the robot is ready to go
void initialize_rover_logic(){
    // Set the initial state to...well, you know, the initial state
    state = state_initial;

    // These variables keep track of which parts of the mission we've completed
    // We set them all to false just to be safe
    flag_collected_sample = FALSE;
    flag_has_sample = FALSE;
    flag_deposited_sample = FALSE;
    flag_canyon_navigated = FALSE;
    flag_ready_for_lander = FALSE;

    // Make sure the servo is at a good angle
    set_servo_angle(SERVO_RESTING_ANGLE);
    
    // Make sure we're using the right photodiode instead of the laser photodiode
    set_active_photodiode(SAMPLE_PHOTODIODE);

    // Make sure the laser is off so it doesn't hog the current
    disable_laser();

    // This next bit is weeeeeird. If we try to turn the motors on straight up
    // the left one will fire up 0.5-2 seconds before the right one, leading to
    // the robot skewing itself!!! To fix this, we turn the motors on while making sure they
    // get zero signals to turn (by setting their duty cycle to 0)
    // Then we wait a bunch to let both pwm signals initialize before resetting the 
    // duty cycles in initialize rover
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


void rover_logic_run(){
    state();
}

// robot's starting state
// follow the starting line until it disappears
// then turns until it hits the line and moves to canyon navigation
void state_initial(){
    // Show that we're in the initial state (normal line following has the led enabled)
    disable_debug_led();

    // Set the pwm duty cycles back to what they were before (see initialize_rover_logic())
    set_pwm_1_duty_cycle(0.5f);
    set_pwm_2_duty_cycle(0.5f);

    // Disable the debug led entirely and switch it to an input so we can read from the far left qrd sensor
    disable_debug_and_enable_far_qrd();

    // This code here is a replacement for a low-pass filter
    // Basically instead of reading the far qrd's potentially noisy output it averages it out
    // over multiple cycles and once the average value is high (meaning we've reached the lander junction)
    // then it moves on to the next segment
    float line_average = 0.0f;
    const float weight = 0.25f;

    while(line_average < 0.5f){
        follow_line_with_pid(&line_follower_fast_start);
        line_average = weight * line_average + (1 - weight) * FAR_LINE_SENSOR_SEEING_WHITE;
    }
    

    // Set a constant forwards-speed and wait until we're off of the line
    rover_set_constant_speed(line_follower_slow_accurate.base_speed,line_follower_slow_accurate.base_speed);
    while(is_on_line()){}
    
    // Once we know we're off the line for good, we set a constant pivoting speed to the left
    // When two of more sensors are on the line (is_partially_on_line), we switch out of the state
    // and enable line following!
    
    rover_set_constant_speed(-30.0f, 30.0f);
    while(!is_partially_on_line()){} // wait until you're on the line

    // Re-enable the debug led :)
    disable_far_qrd_and_enable_debug();
    return_to_line_following();
}

// this is what's running when none of the other tasks are
// see line_following.h for more details on how that works
// We follow the line using pid control and switch to other tasks depending
// on the readings from our various sensors
void state_follow_line(){
    // LED on + on line: in line following state
    follow_line_with_pid(&line_follower_slow_accurate);    

    // Grab the values for the wall distance sensors so we don't keep
    // redoing the same calculations over and over (slowing down our ability to line-follow)
    float wall_distance_left = get_wall_distance_left();
    float wall_distance_right = get_wall_distance_right();
    float wall_distance_center = get_wall_distance_center();
    
    // This is the distance where we consider each side ultrasonic sensor to be seeing a wall
    const float wall_detection_distance = 12.0f;


    // Failsafe for if the robot is about to run into something. First, it backs up
    // then if it thinks it's in the canyon it will switch to canyon navigation,
    // otherwise it will do a full 180 (because the only other case where this would happen would be
    // if we've just left the canyon and turned the wrong direction)
    if(wall_distance_center < 8.0f){
        
        rover_move_distance(7.5f, 0.3f, MOTOR_BWD);

        // if we're not on the line and either of our distance sensors are seeing a wall, we're probably in the canyon
        if(!is_on_line() && (wall_distance_left < wall_detection_distance || wall_distance_right < wall_detection_distance)) {
            enter_canyon();
        } else {
            rover_turn_degrees(90, 0.2, 0, CLOCKWISE);
            rover_set_constant_speed(25, -25);
            while(!is_partially_on_line()){}
            rover_set_constant_speed(25, 25);
            return;
        }
    }

    // EXIT CONDITIONS:
    // (1) not yet picked up sample + IR sensor detects something --> state_sample_collect
    // (2) line disappears + see wall ahead or to side --> state_canyon
    // (3) already picked up sample + see walls to both sides + nothing straight ahead + still sees line --> state_sample_deposit
    // (4) all other missions accomplished --> state_look_for_lander


    // Condition (1)
    if(!flag_has_sample && SENSOR_IR_SAMPLE_VOLTAGE > IR_PHOTODIODE_THRESHOLD){
        state = state_sample_collect;
        return;
    }
    
    // Condition (2)
    if(!is_on_line() && (wall_distance_left < wall_detection_distance || wall_distance_right < wall_detection_distance)){        
        enter_canyon();
        return;
    }
    

    // Condition (3)
    if(flag_has_sample && (wall_distance_left < 14.5f && wall_distance_right < 14.5f) && wall_distance_center > 12 && (is_on_line())){
        state = state_sample_deposit;
        return;
    }

    if(flag_ready_for_lander && FAR_LINE_SENSOR_SEEING_WHITE){
        state = state_enter_lander;
    }
}

// state for picking up the ping pong ball
// should back into the sample collector
// this is an entirely scripted motion
void state_sample_collect(){
    enable_debug_led();
    
    // Make sure the servo is in position to block the ball
    set_servo_angle(SERVO_RESTING_ANGLE);
    WAIT(1000)

    // Move forward a bit, then pivot and drive backwards blindly
    // If all goes according to plan we should back straight into the lever
    // and drop the ball into our collection basket
    rover_move_distance(2.25f, 0.1f, MOTOR_FWD);
    rover_turn_degrees(90, 0.1, 0, COUNTERCLOCKWISE);
    set_servo_angle(SERVO_RESTING_ANGLE);
    rover_move_distance(10.5f, 0.2f, MOTOR_BWD);
    
    // Here we stall waiting for the ball to drop down
    WAIT(15000)
    WAIT(15000)
    WAIT(15000)
    WAIT(15000)
    WAIT(15000)
    WAIT(15000)
    WAIT(15000)
    WAIT(15000)
    WAIT(15000)
    WAIT(15000)

    // Great, now time to find the line again! Instead of scripting this motion,
    // it's more consistent to drive forward until crossing the line, then pivoting
    // in place until we find it again

    // Move forward indefinitely
    rover_set_constant_speed(30, 30);
    
    // Wait until we're on the line. Then wait until we're off it
    // Effectively this waits for us to cross the line
    while(sensor_line_center + sensor_line_right + sensor_line_left < 2){}
    while(sensor_line_center + sensor_line_right + sensor_line_left > 0.1){}

    disable_debug_led();
    
    // Pivot in place until we see the line again
    rover_set_constant_speed(20, -20);
    while(sensor_line_center + sensor_line_right + sensor_line_left < 2){}

    // Register that (a) we completed this mission and (b) we are currently holding a sample
    // flag_collected_sample will never be reset, but flag_has_sample is set to false once dropping
    // off the sample at the sample drop-off bins
    flag_collected_sample = TRUE;
    flag_has_sample = TRUE;

    // Return to line-following
    return_to_line_following();
}

void state_sample_deposit(){
    // Servo should already be at resting angle but nice to make sure
    set_servo_angle(SERVO_RESTING_ANGLE);

    // Sample the ball's color a few times then average it
    // just in case of sensor noise. Replaces a low-pass filter
    // at the cost of a little performance time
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

    // Move forward a little, then pivot slightly and back up
    const float turn_angle = 50;
    const float fwd_distance = 6.5;
    
    rover_move_distance(6.0f, 0.2f, MOTOR_FWD);
    rover_turn_degrees(turn_angle, 0.1f, 0, turn_direction);

    // Before we back up we trigger the servo to drop the ball gate
    // This both gives the ball more time to fall out as well as allows it go be launched backwards
    // a little by our own backwards momentum
    set_servo_angle(90);

    // Then back up
    rover_move_distance(fwd_distance, 0.2f, MOTOR_BWD);
    
    enable_debug_led();

    // Wait a bit to allow the ball to fall out
    WAIT(32000)
    WAIT(32000)
    WAIT(32000)
    WAIT(32000)
    WAIT(32000)
    WAIT(32000)
    WAIT(32000)
    WAIT(32000)
    WAIT(32000)
    
    // Finding the line again is a little tricky :|
    // We first retrace our steps but then to be sure we back up until we're solidly on the line
    rover_move_distance(fwd_distance - 1, 0.2f, MOTOR_FWD);
    rover_turn_degrees(turn_angle * 0.8f, 0.1, 0, 1 - turn_direction);
    rover_move_distance(8, 0.2f, MOTOR_BWD);

    // Back up until we're on the lien
    rover_set_constant_speed(-25, -25);
    while(!is_partially_on_line()){}
    
    set_servo_angle(SERVO_RESTING_ANGLE); // reset the servo angle
    disable_debug_led();

    // Set flags so the line following state knows how the mission is going
    flag_deposited_sample = TRUE;
    flag_has_sample = FALSE;
    
    // Return to line following state
    rover_set_constant_speed(25, 25);
    return_to_line_following();
}

static int turn_count = 0;
// Helper function for entering the canyon
// This is mostly a holdover from back when we were testing out multiple
// canyon navigation states. It bursts forward quickly and then enters the canyon state
void enter_canyon(){
    turn_count = 0;
    rover_move_distance(14.0f, 0.3f, MOTOR_FWD);
    state = state_canyon_new_and_refined;
}


// Hibrid between traditional canyon navigation and pid wall-following
// We use wall following to keep us centered when driving straight but then manually pivot at junctions
void state_canyon_new_and_refined() {
    // LED off + in canyon: canyon mode
    // disable_debug_led();

    // disable both photodiodes. I think this reduces the time it takes for
    // the multiplexer to update the values for each ultrasonic sensor
    set_active_photodiode(1000);
    
    const PID pid_canyon_2 = {
        32.0f, 320.0f, 3.0f, 0.0, 1.0, 0
    };
    
    // Again, poll the sensors here to avoid extra calculations when we read from them later
    static float distance_left;
    static float distance_right;
    static float distance_center;

    distance_left = distance_left * 0.2f + get_wall_distance_left() * 0.8f;
    distance_right = distance_right * 0.2f + get_wall_distance_right() * 0.8f;
    distance_center = distance_center * 0.4f + get_wall_distance_center() * 0.6f;
    float left_right_difference = absolute_value_float(distance_left - distance_right);
    static float line_value_average = 0;

    // If we see a wall ahead and one of the sensors is reading super far out, we assume we've reached
    // a junction, and we call the turn function (see below)
    if(distance_center < 14 && left_right_difference > 12.5f){
        line_value_average = 0;
        canyon_turn();
    } else {
        if(distance_right < 6.5f){
            rover_set_constant_speed(pid_canyon_2.base_speed, pid_canyon_2.base_speed + 3.0f);
        } else if (distance_left < 6.5f){
            rover_set_constant_speed(pid_canyon_2.base_speed + 3.0f, pid_canyon_2.base_speed);
        } else {
            rover_set_constant_speed(pid_canyon_2.base_speed, pid_canyon_2.base_speed);
        }
        // Otherwise, we continue straight as normal. If one of the walls is dramatically further out then
        // we just drive straight, otherwise we try to center ourselves using pid control
        // const float distance_threshold = 5.0f;
        // float sensor_difference = absolute_value_float(distance_left - distance_right);
        
        // // LED on + canyon mode: useing pid control
        // set_debug_led_state(sensor_difference < distance_threshold);
        
        // if(sensor_difference > distance_threshold){
        //     rover_set_constant_speed(pid_canyon_2.base_speed, pid_canyon_2.base_speed);
        // } else {
        //     follow_wall_with_pid(&pid_canyon_2, 8.0f, 8.0f, 3.0f);
        // }        
    }

    if(turn_count > 2){
        // Again, we average out the values of our line sensors to avoid noise
        // once we're sure we're on the line, we trigger the logic for exiting the canyon
        const float weight = 0.91f; // the joey constant is 0.94 (for 1.9f line value avg)
        float line_value = sensor_line_left + sensor_line_center + sensor_line_right;
        line_value_average = (1 - weight) * line_value + weight * line_value_average;

        if (line_value_average > 1.9f && distance_center > 22 && left_right_difference > 12.5f){
            enable_debug_led();
            exit_canyon_mode();
        } else {
            disable_debug_led();
        }
    }
}


void canyon_turn(){
    // Keeps track of whether a decision was made to turn or not
    unsigned short turned = TRUE;

    // Keeps track of our last turn direction in case we get stuck
    static int last_turn_direction = 0;
    
    // We want to be sure we're turning in the right direction, so we
    // take a few samples of each of our distance sensors
    // (keep in mind, we're still driving forward!)
    rover_set_constant_speed(-24, -24);
    
    const int samples = 4;
    float distance_left = 0;
    float distance_right = 0;
    float distance_center = 0;
    
    for(int i = 0; i < samples; i++){
        distance_left += get_wall_distance_left();
        distance_right += get_wall_distance_right();
        distance_center += get_wall_distance_center();
    }

    distance_left /= samples;
    distance_right /= samples;
    distance_center /= samples;        

    rover_move_distance(8.0f, 0.25f, MOTOR_BWD);
    // If our center distance is high, DON'T TURN!
    // if(distance_center > 22) {
    //     return;
    // }
    
    // If our center distance is low, BACK UP BEFORE TURNING!
    // while(get_wall_distance_center() < 18.0f){}

    // If the left wall is further out than the right wall by a reasonable margin, turn to the left
    // If the right wall is further our than the left wall by a reasonable margin, turn to the right
    // If neither is further out, we assume we've overshot a turn and are now running face-first into a wall
    // We then turn the opposite direction we last turned, which we hope will get us on the right track
    // For some reason turning 110 degrees is more accurate than 90. Probably our measurements are off.
    if(distance_left - distance_right > 2.0f) {
        rover_turn_degrees(110, 0.2f, 0, COUNTERCLOCKWISE);
        last_turn_direction = COUNTERCLOCKWISE;
    } else if(distance_right - distance_left > 2.0f) {
        rover_turn_degrees(110, 0.2f, 0, CLOCKWISE);
        last_turn_direction = CLOCKWISE;
    } else {
        rover_move_distance(3, 0.2f, MOTOR_BWD);
        
        if(distance_left > 15.75f && distance_right > 15.75f){
            rover_turn_degrees(110, 0.2f, 0, 1 - last_turn_direction);
        } else {
            turned = FALSE;
        }
    }

    // If we ended up turning pause for a second so we don't slide
    if(turned){
        turn_count += 1;
        set_pwm_1_duty_cycle(0);
        set_pwm_2_duty_cycle(0);
        WAIT(10000)
        WAIT(10000)
        WAIT(10000)
        set_pwm_1_duty_cycle(0.5f);
        set_pwm_2_duty_cycle(0.5f);

        // Now SPRINT forward so we don't think we're at another junction
        rover_move_distance(18.0f, 0.3f, MOTOR_FWD);
    }
}


void exit_canyon_mode() {
    // LED super bright + in canyon: thinks it's at the exit
    enable_debug_led();

    // Sample the left and right distance sensors a few times to get an accurate reading
    float distance_left = 0.0f;
    float distance_right = 0.0f;
    const int samples = 3;
    for (int i = 0; i < samples; i++) {
        distance_left += get_wall_distance_left();
        distance_right += get_wall_distance_right();
    }

    distance_left /= samples;
    distance_right /= samples;
    
    // If the sensors are different from each other in any way, set a wall direction (positive: right, negative: left)
    float wall_direction = distance_right - distance_left;
    const float min_distance = 1.5f;
    
    if(wall_direction > min_distance){
        wall_direction = 1;
    } else if (wall_direction < -min_distance) {
        wall_direction = -1;
    }
    
    // Move forward until we just pass the line
    // then start turning in the direction of the line (oposite direction of the canyon wall)
    // and keep turning untill we regrab the line
    rover_set_constant_speed(29, 29);
    
    while(is_on_line()){}
    rover_set_constant_speed(29 * wall_direction, -29 * wall_direction);
    WAIT(10000)
    WAIT(10000)
    WAIT(10000)

    // Once two out of three sensors are on the line, we count it as on the line and start line following
    unsigned int counter = 0;
    while(!is_partially_on_line()) {
        counter++;
        if(counter > 80000){
            rover_set_constant_speed(0, 0);
            return;
        }
    }
    
    flag_canyon_navigated = TRUE;

    follow_line_with_pid(&line_follower_slow_accurate);

    // Re-enable the sample photodiode since we're no longer relying on the ultrasonic sensors as much
    set_active_photodiode(SAMPLE_PHOTODIODE);
    return_to_line_following();
}


void return_to_line_following(){
    // Condition (4)
    if(flag_canyon_navigated && flag_collected_sample && flag_deposited_sample){
        flag_ready_for_lander = TRUE;
        disable_debug_and_enable_far_qrd();
    }

    state = state_follow_line;
}

// We used to detect the lander by line following with two qrds and using the left one to find the junction
// But that was too bug-prone so now this function is slightly less relevant
// We used to use it to pivot until the left qrd was no longer on the line
// Now we use it to enable the far qrd (which is powered by the debug button pin and sends a signal to the led pin)
void switch_to_final_stretch() {
    disable_debug_and_enable_far_qrd();
    
    // WAIT(10000)

    // if(FAR_LINE_SENSOR_SEEING_WHITE){
    //     if(get_wall_distance_left() < 12 || get_wall_distance_right() < 12){
    //         exit_canyon_mode();
    //     }
    // }
    // state = state_look_for_lander;
}

// once all tasks have been completed, the robot knows the lander is coming right up
// in the future we might want to track the distance we've traveled on average and use that to count the number of tiles
// that we've probably traveled, then use that as another metric for switching to this state
void state_look_for_lander() {
    // Average out the value of the far qrd (to avoid a low-pass filter)
    const float weight = 0.65f;
    static float far_qrd_average = 0.0f;

    // Follow the line until the far qrd sees something
    while(1){
        follow_line_with_pid(&line_follower_slow_accurate);
        far_qrd_average = (1 - weight) * FAR_LINE_SENSOR_SEEING_WHITE + weight * far_qrd_average;
        if(far_qrd_average < 0.5f){
            if(get_wall_distance_left() > 12 && get_wall_distance_right() > 12){
                break;
            } else {
                float wall_direction = get_wall_distance_right() - get_wall_distance_left();
                const float min_distance = 1.5f;
                while(FAR_LINE_SENSOR_SEEING_WHITE){}
    
                if(wall_direction > min_distance){
                    wall_direction = 1;
                } else if (wall_direction < -min_distance) {
                    wall_direction = -1;
                    disable_debug_led();
                }

                rover_set_constant_speed(29 * wall_direction, -29 * wall_direction);
                while(!is_partially_on_line()){}
                rover_set_constant_speed(25, 25);
            }
        }
    }

    // Now enter the lander
    disable_far_qrd_and_enable_debug();
    state = state_enter_lander;
}


// Entirely scripted state where we back into the lander
void state_enter_lander(){
    enable_debug_led();

    rover_move_distance(2.0f, 0.1f, MOTOR_FWD);
    rover_turn_degrees(90, 0.2f, 0, CLOCKWISE);
    rover_move_distance(19.0f, 0.475f, MOTOR_BWD);
    rover_set_constant_speed(0, 0);
    
    state = state_antenna_seek;
}

// 
void state_antenna_seek(){
    // Stop, disable the laser (just to be sure) and switch our active photodiode to the one on the laser
    rover_set_constant_speed(0, 0);
    disable_laser();
    set_active_photodiode(LASER_PHOTODIODE);
    
    // Run the function to get the antenna angle until it's in a more or less acceptable range
    float antenna_angle = 0.0f;
    while(antenna_angle < 20 || antenna_angle > 70){
        antenna_angle = get_antenna_angle();
    }

    // Move our servo into position and wait a bit to allow it to get there
    set_servo_angle(antenna_angle);
    WAIT(32000)
    WAIT(32000)
    WAIT(32000)

    // Now we enable the laser and switch to the final state!
    enable_laser();
    set_active_photodiode(SAMPLE_PHOTODIODE);
    state = state_final;
}


void state_final(){
    // do nothing
    // or maybe do a little victory dance
    // either way, you're done!!!
}


// Take a bunch of samples from the laser photodiode at each angle and keep track of the one that
// was the strongest out of the bunch. Could maybe use some hardware filtering
float get_antenna_angle() {
    const float base_angle = 5.0f;
    const float max_angle = 80;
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

    // Add 5 degrees to account for undershooting
    return max_voltage_angle;
}

#endif