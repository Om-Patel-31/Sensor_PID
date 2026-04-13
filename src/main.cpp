#include "vex.h"
#include "robot.h"
#include <cmath>

using namespace vex;


//************************************//
// NECESSARY DECLARATIONS             //
vex::brain       Brain;               //
vex::controller  Controller;          //
//************************************//


//************************************//
// SENSOR DECLARATION                 //
vex::inertial IMU(PORT1, right);      //
//************************************//


//**************************************************************//
// DRIVETRAIN DECLARATION                                       //
vex::motor l_f(PORT1, ratio18_1, false);                        // Left Front
vex::motor l_b(PORT2, ratio18_1, false);                        // Left Back
vex::motor r_f(PORT3, ratio18_1, false);                        // Right Front
vex::motor r_b(PORT4, ratio18_1, false);                        // Right Back
vex::motor_group l(l_f, l_b);                                   // Group of Left Motors
vex::motor_group r(r_f, r_b);                                   // Group of Right Motors
//**************************************************************//

//**********************//
double kP = 0.5;        // Proportional Gain
double kI = 0.01;       // Integral Gain
double kD = 0.1;        // Derivative Gain
double kHeading = 3.0;         //
//**********************//  

//*************************************************//
//MAIN CODE                                        //
int main() {                                       //
    IMU.calibrate();                               // Calibrate inertial sensor
                                                   //
    // drive(100);                                 // Drive 100mm
}                                                  //
//*************************************************//
