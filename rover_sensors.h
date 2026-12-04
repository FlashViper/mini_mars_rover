#ifndef ROVER_SENSORS
#define ROVER_SENSORS

#include "xc.h"
#include "analog_to_digital.h"
#include "constants.h"
#include "rover_math.h"

#define CHANGE_NOTIFICATION _CNInterrupt(void)
#define INCHES_PER_MILLIVOLT 12.0f / 300.0f
#define SAMPLE_PHOTODIODE 1
#define LASER_PHOTODIODE 0
#define IR_PHOTODIODE_THRESHOLD 1.0f

// TO DO: UPDATE PLEASE!!!!!
#define BUFFER_ID_ULTRASONIC_LEFT ADC1BUF4
#define BUFFER_ID_ULTRASONIC_CENTER ADC1BUF14
#define BUFFER_ID_ULTRASONIC_RIGHT ADC1BUF12
#define BUFFER_ID_SAMPLE ADC1BUF0
#define BUFFER_ID_ANTENNA ADC1BUF1
#define PIN_ID_BALL_SENSOR _RB8

#define LEFT_LINE_SENSOR_SEEING_WHITE _RB15
#define CENTER_LINE_SENSOR_SEEING_WHITE _RB14
#define RIGHT_LINE_SENSOR_SEEING_WHITE _RB13

#define GET_ULTRASONIC_VOLTAGE_LEFT() read_pin_voltage(BUFFER_ID_ULTRASONIC_LEFT)
#define GET_ULTRASONIC_VOLTAGE_CENTER() read_pin_voltage(BUFFER_ID_ULTRASONIC_CENTER)
#define GET_ULTRASONIC_VOLTAGE_RIGHT() read_pin_voltage(BUFFER_ID_ULTRASONIC_RIGHT)

#define SENSOR_IR_SAMPLE_VOLTAGE read_pin_voltage(BUFFER_ID_SAMPLE) / 1000 // convert to V from mV
#define SENSOR_IR_ANTENNA_VOLTAGE read_pin_voltage(BUFFER_ID_ANTENNA) / 1000 // convert to V from mV
#define BALL_IS_WHITE (1 - PIN_ID_BALL_SENSOR)

static unsigned short sensor_line_left = 0;
static unsigned short sensor_line_center = 0;
static unsigned short sensor_line_right = 0;

void update_line_sensors();
void set_active_photodiode(unsigned short photodiode);

void initialize_rover_sensors(){
    // set up qrd sensors to fire the change notification interrupt whenever
    // one of them flips from high to low
    // (see page 166 of packet I pretty much copied it word for word)
    
    // Initialize color sensor (left)
    _ANSB15 = DIGITAL;
    _TRISB15 = INPUT; 
    _CN11IE = ENABLED; // enable change interrupt on pin 18 (Change notification 11)
    _CN11PUE = DISABLED; // disable pull up resistor
    _CN11PDE = DISABLED; // disable pull down resistor
    
    // (center)
    _ANSB14 = DIGITAL;
    _TRISB14 = INPUT; 
    _CN12IE = ENABLED; // enable change interrupt on pin 17 (Change notification 12)
    _CN12PUE = DISABLED; // disable pull up resistor
    _CN12PDE = DISABLED; // disable pull down resistor (we already have one)

    // (right)
    _ANSB13 = DIGITAL;
    _TRISB13 = INPUT;
    _CN13IE = ENABLED;
    _CN13PUE = DISABLED;
    _CN13PDE = DISABLED;

    // (ball)
    _TRISB8 = INPUT;
    
    // Enable change notification interrupts
    _CNIE = ENABLED;
    _CNIP = 6; // set priority
    _CNIF = 0; // clear interrupt flag
    
    // Initialize Ultrasonic distance sensors
    // Left (temporarily on pin 6 (B2, CN6) until we add in the laser photodiode)
    _ANSB2 = ANALOG;
    _TRISB2 = INPUT;

    // // Right (pin 8 (A3, CN14))
    _ANSA3 = ANALOG;
    _TRISA3 = INPUT;

    // // Center (pin 16 (B12, CN14))
    _ANSB12 = ANALOG;
    _TRISB12 = INPUT;

    // Initialize IR photodiodes
    _ANSA0 = ANALOG;
    _TRISA0 = INPUT;
    _ANSA1 = ANALOG;
    _TRISA1 = INPUT;

    configure_analog_to_digital(4);
    UNLOCK_ANALOG_TO_DIGITAL_CONFIGURATION();
    _CSS4 = 1; // enable a2d on pin 6
    _CSS14 = 1; // enable a2d on pin 8
    _CSS12 = 1; // enable a2d on pin 16
    LOCK_ANALOG_TO_DIGITAL_CONFIGURATION();

    set_active_photodiode(SAMPLE_PHOTODIODE);
    
    // Initialize IR Sensor (left)
    // Initialize IR Sensor (right)
    // etc

    update_line_sensors();

    // initialize pin change interrupts
}

void update_line_sensors(){
    // QRD sensors
    // invert because high voltage means it's over a dark surface
    // (condition) ? <true value> : <false value> is a shortcut for using if statements
    sensor_line_left = LEFT_LINE_SENSOR_SEEING_WHITE ? FALSE : TRUE;
    sensor_line_center = CENTER_LINE_SENSOR_SEEING_WHITE ? FALSE : TRUE;
    sensor_line_right = RIGHT_LINE_SENSOR_SEEING_WHITE ? FALSE : TRUE;
}


void set_active_photodiode(unsigned short photodiode){
    UNLOCK_ANALOG_TO_DIGITAL_CONFIGURATION();
    _CSS0 = (photodiode == SAMPLE_PHOTODIODE);
    _CSS1 = (photodiode == LASER_PHOTODIODE);
    LOCK_ANALOG_TO_DIGITAL_CONFIGURATION();
}


float sharp_sensor_voltage_to_distance(float voltage){
    float voltage_clamped = clamp(voltage / 1000, 0, 3.3f);
    float voltage_squared = voltage_clamped * voltage_clamped;
    // constants obtained by fitting a cubic polynomial to measured voltage data
    // https://www.desmos.com/calculator/kthettnjcz
    return (-2.05556f) * (voltage_squared * voltage_clamped) + (14.84557f) * (voltage_squared) - (37.03919f) * (voltage_clamped) + (36.07323f);
}

// void update_proximity_sensors(){
//     sensor_distance_left = WALL_ON_LEFT ? TRUE : FALSE;
//     sensor_distance_forward = WALL_AHEAD ? TRUE : FALSE;
//     sensor_distance_right = WALL_ON_RIGHT ? TRUE : FALSE;
// }

unsigned short is_on_line() {
    return sensor_line_center || sensor_line_left || sensor_line_right;
}

unsigned short is_partially_on_line() {
    return sensor_line_center + sensor_line_left + sensor_line_right > 1.9f;
}


float get_wall_distance_left(){
    return INCHES_PER_MILLIVOLT * GET_ULTRASONIC_VOLTAGE_LEFT();
}

float get_wall_distance_center(){
    return INCHES_PER_MILLIVOLT * GET_ULTRASONIC_VOLTAGE_CENTER();
    // return sharp_sensor_voltage_to_distance(GET_ULTRASONIC_VOLTAGE_CENTER());
}

float get_wall_distance_right(){
    return INCHES_PER_MILLIVOLT * GET_ULTRASONIC_VOLTAGE_RIGHT();
}



// INTERRUPTS -------------------------------------------------

// see pages 165 and 166 of packet
INTERRUPT CHANGE_NOTIFICATION {
    _CNIF = 0; // clear interrupt flag
    update_line_sensors();
    // update_proximity_sensors();
}

#endif