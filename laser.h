#ifndef ROVER_LASER
#define ROVER_LASER

#include "xc.h"
#include "constants.h"

#define LASER_IO_PIN _LATB9

void initialize_laser();
void enable_laser();
void disable_laser();


void initialize_laser(){
    // configure laser on pin 13 (B9)
    _TRISB9 = OUTPUT;

    // disable the laser by default (it draws a lot of current)
    disable_laser();
}

void enable_laser(){
    LASER_IO_PIN = ENABLED;
}

void disable_laser(){
    LASER_IO_PIN = DISABLED;
}

#endif