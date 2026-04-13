// Shared robot devices and control interfaces.
#pragma once

#include "vex.h"

extern vex::brain Brain;
extern vex::controller Controller;

extern vex::inertial IMU;

extern vex::motor l_f;
extern vex::motor l_b;
extern vex::motor r_f;
extern vex::motor r_b;
extern vex::motor_group l;
extern vex::motor_group r;

void drive(double distance);

extern double kP;
extern double kI;
extern double kD;

extern double kHeading;