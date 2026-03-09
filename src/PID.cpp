#include "vex.h"
#include "robot.h"
#include <cmath>

using namespace vex;

//***************************************************************//
double error;                                                    // Difference between where you want to be and your current position
double pv;                                                       // your current position
//***************************************************************//
double t_now;                                                    // the current time in the while loop
double t_previous = 0.0;                                         // previous loop timestamp in ms
//***************************************************************//
double e_now;                                                    // the current error value for the loop
double e_prev;                                                   // the time at this exact moment
//***************************************************************//
double i_old;                                                    // the accumulated integral sum
//***************************************************************//
double dx;                                                       // the derivative of the error
double dt;                                                       // the change in time between loops
//***************************************************************//
double output;                                                   // the final calculated motor power
double correction;                                               // the stabilization value from the IMU
//***************************************************************//
const double wD = 3.25;                                          // Wheel diameter in inches
const double wC = wD * 25.4;                                     // Wheel circumference in mm
//***************************************************************//
double avgDegrees;                                               // The average of travelled distance measured by motor encoders in degrees
//***************************************************************//


//**************************************************************************//
//PID LOOP                                                                  //
void drive(double distance)                                                 // Function to drive specific distance in mm
{                                                                           //
    l.setPosition(0, vex::deg);                                             // Sets the left motor group encoder to 0 degrees
    r.setPosition(0, vex::deg);                                             // Sets the right motor group encoder to 0 degrees
    IMU.resetRotation();                                                    // Reset IMU Rotation
    t_previous = Brain.Timer.time();                                        // Capture starting timestamp
    i_old = 0.0;                                                            // Reset integral accumulator for each move
    e_prev = 0.0;                                                           // Reset previous error for derivative term
                                                                            //
    while(true)                                                             // Loops until distance is reached
    {                                                                       //
        avgDegrees = (l.position(vex::deg) + r.position(vex::deg)) / 2.0;   // Calculates average rotation of both motor groups
        pv = (avgDegrees / 360.0) * wC;                                     // Coverts average degrees into distance in mm
        t_now = Brain.Timer.time();                                         //
                                                                            // Captures the current timestamp
        dt = (t_now - t_previous) / 1000.0;                                 // Calculates time elapsed in seconds
        if (dt <= 0) {dt = 0.01;}                                           // Prevents division by zero
                                                                            //
        error = distance - pv;                                              // Calculates remaining distance to target
                                                                            //
        i_old += (error * dt);                                              // Adds current error to the integral sum
                                                                            //
        dx = (error - e_prev) / dt;                                         // Calculates rate of change of the error
                                                                            //
        output = (kP * error) + (kI * i_old) + (kD * dx);                   // Standard PID formula for motor power
                                                                            // 
        correction = IMU.rotation(vex::degrees) * (kP * 3.0);               // Calculates steering adjustment using IMU
                                                                            //
        if (output > 100) output = 100;                                     // Limits maximum forward speed to 100%
        if (output < -100) output = -100;                                   // Limits maximum reverse speed to -100%
                                                                            //
        l.spin(vex::forward, output - correction, vex::pct);                // Applies power and correction to left motors
        r.spin(vex::forward, output + correction, vex::pct);                // Applies power and correction to right motors
                                                                            //
        e_prev = error;                                                     // Saves current error for the next loop
        t_previous = t_now;                                                 // Saves current time for the next loop
                                                                            //
        if (std::fabs(error) < 5.0) {                                       // Checks if robot is within 5mm of target
            l.stop();                                                       // Engages brakes on the left motors
            r.stop();                                                       // Engages brakes on the right motors
            break;                                                          // Exits the while loop
        }                                                                   //
                                                                            //
        wait(1, vex::msec);                                                 // Brief pause to allow sensor updates
    }                                                                       //
}                                                                           //
//**************************************************************************//