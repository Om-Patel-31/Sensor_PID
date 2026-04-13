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
double e_prev;                                                   // the time at this exact moment
//***************************************************************//
double i;                                                        // the accumulated integral sum
double mI = 50.0;                                                // max integral. tune if there is any oscillation.
//***************************************************************//
double d;                                                        // the derivative of the error
double dt;                                                       // the change in time between loops
double d_prev = 0.0;                                             // previous derivative
//***************************************************************//
double output;                                                   // the final calculated motor power
double correction;                                               // the stabilization value from the IMU
//***************************************************************//
double l_power;                                                  //
double r_power;                                                  //
//***************************************************************//
const double max_T = 5000.0;                                     // Timeout in ms for one drive() call
const double adaptErrorBand = 200.0;                             // Error magnitude that enables full adaptive boost
const double adaptDerivBand = 250.0;                             // Derivative magnitude used to suppress integral near transients
const double integralWindow = 120.0;                             // Integrate only near target to reduce windup
//***************************************************************//
const double wD = 3.25 * M_PI;                                   // Wheel diameter in inches
const double wC = wD * 25.4;                                     // Wheel circumference in mm
//***************************************************************//
double avgDegrees;                                               // The average of travelled distance measured by motor encoders in degrees
//***************************************************************//
//AUTO-TUNING METRICS                                                      //
struct PerfMetrics {
    double maxOvershoot;                                                    // Peak error magnitude past setpoint
    double settlingTime;                                                    // Time to reach ±5mm steady state (ms)
    double oscillationCount;                                                // Number of zero-crossings in error signal
    double totalAbsError;                                                   // Sum of |error| over entire move
};
PerfMetrics history[5];                                                     // Store last 5 drive performance records
int historyIndex = 0;                                                       // Current write position in circular buffer
bool hasConverged = false;                                                  // Flag: system reached stable tuning
int convergenceCounter = 0;                                                 // Drives with acceptable performance
//***************************************************************//

//**************************************************************************//
//AUTO-TUNE FUNCTION                                                        //
void autoTune() {
    if (convergenceCounter >= 3) return;                                    // Skip if already well-tuned
    
    double avgOvershoot = 0.0, avgSettling = 0.0, avgOscillation = 0.0;
    int validCount = 0;
    for (int i = 0; i < 5; i++) {
        if (history[i].settlingTime > 0) {
            avgOvershoot += history[i].maxOvershoot;
            avgSettling += history[i].settlingTime;
            avgOscillation += history[i].oscillationCount;
            validCount++;
        }
    }
    if (validCount == 0) return;
    avgOvershoot /= validCount;
    avgSettling /= validCount;
    avgOscillation /= validCount;
    
    const double maxOvershootThreshold = 15.0;                              // mm, acceptable peak error
    const double settlingTimeTarget = 400.0;                                // ms, target settle time
    const double maxOscillationThreshold = 2.0;                             // acceptable zero-crossings
    
    bool tuned = (avgOvershoot < maxOvershootThreshold) && 
                 (avgSettling < settlingTimeTarget) && 
                 (avgOscillation < maxOscillationThreshold);
    
    if (tuned) {
        convergenceCounter++;
        return;
    }
    convergenceCounter = 0;                                                 // Reset counter if performance dips
    
    const double tuneRate = 0.08;                                           // Conservative 8% adjustment per iteration
    
    if (avgOvershoot > maxOvershootThreshold) {
        kP *= (1.0 - 0.15 * tuneRate);                                      // Reduce P to cut overshoot
        kD *= (1.0 + 0.20 * tuneRate);                                      // Increase D for damping
    }
    if (avgSettling > settlingTimeTarget && avgOvershoot < 8.0) {
        kP *= (1.0 + 0.12 * tuneRate);                                      // Increase P to speed up settling
    }
    if (avgOscillation > maxOscillationThreshold) {
        kI *= (1.0 - 0.10 * tuneRate);                                      // Reduce I to stop oscillation
        kD *= (1.0 + 0.10 * tuneRate);                                      // Boost D for stability
    }
    if (avgOscillation < 0.5 && avgSettling > 300.0) {
        kI *= (1.0 + 0.08 * tuneRate);                                      // Increase I if no oscillation but slow
    }
    
    kP = std::fmax(0.1, std::fmin(2.0, kP));                                // Bound all gains to safe ranges
    kI = std::fmax(0.001, std::fmin(0.5, kI));
    kD = std::fmax(0.01, std::fmin(1.0, kD));
}
//**************************************************************************//

//**************************************************************************//
//PID LOOP                                                                  //
void drive(double distance)                                                 // Function to drive specific distance in mm
{                                                                           //
    l.setPosition(0, vex::deg);                                             // Sets the left motor group encoder to 0 degrees
    r.setPosition(0, vex::deg);                                             // Sets the right motor group encoder to 0 degrees
    IMU.resetRotation();                                                    // Reset IMU Rotation
    const double move_start = Brain.Timer.time();                           // Fixed timestamp for timeout elapsed-time check
    t_previous = move_start;                                                // Capture starting timestamp for dt calculation
    i = 0.0;                                                                // Reset integral accumulator for each move
    e_prev = 0.0;                                                           // Reset previous error for derivative term
    d_prev = 0.0;                                                           // Reset derivative smoothing state
    output = 0.0;                                                           // Reset output to prevent stale value from prior call
    
    PerfMetrics currentMetrics = {0.0, 0.0, 0.0, 0.0};                       // Initialize performance tracker for this drive
    double maxErrorSeen = 0.0;                                              // Peak error magnitude
    double settledTime = 0.0;                                               // When error first entered settling band
    bool hasSettled = false;                                                // Flag: error within ±5mm
    int crossingCount = 0;                                                  // Count sign changes in error
                                                                            //
    while(true)                                                             // Loops until distance is reached (exits via break below)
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
        const double absError = std::fabs(error);                           // Used by adaptive gain scheduling
        if (absError < integralWindow) i += (error * dt);                   // Integrate only in a bounded zone near setpoint
        else i *= 0.98;                                                     // Slowly bleed accumulated integral when far away
        if (i >= mI) i = mI;                                                // When integral term reaches maxIntegral (forward)
        if (i <= -mI) i = -mI;                                              // When integral term reaches maxIntegral (reverse)
                                                                            //
        double d_raw = (error - e_prev) / dt;                               //
        d = 0.7 * d_prev + 0.3 * d_raw;                                     //
        d_prev = d;                                                         //
                                                                            //
        const bool overshootDetected = ((error * e_prev) < 0.0) && (absError > 3.0);
        const double errScale = std::fmin(absError / adaptErrorBand, 1.0);
        const double pAdaptive = kP * (1.0 + (0.45 * errScale));            // Stronger push when far from target

        double iScale = 1.0 - (0.70 * errScale);                            // Reduce integral as error grows
        if (std::fabs(d) > adaptDerivBand) iScale *= 0.50;                  // Suppress integral when error is changing rapidly
        if (overshootDetected) iScale *= 0.40;                              // Aggressively reduce windup after crossing target
        const double iAdaptive = kI * std::fmax(0.10, iScale);

        double dAdaptive = kD * (1.0 + (0.65 * errScale));                  // More damping at high error/speed
        if (overshootDetected) dAdaptive *= 1.35;                           // Extra damping right after overshoot

        output = (pAdaptive * error) + (iAdaptive * i) + (dAdaptive * d);   // Adaptive PID formula for motor power
                                                                            // 
        correction = IMU.rotation(vex::degrees) * kHeading;                 // Calculates steering adjustment using IMU
                                                                            //
        if (output > 100) output = 100;                                     // Limits maximum forward speed to 100%
        if (output < -100) output = -100;                                   // Limits maximum reverse speed to -100%
                                                                            //
        l_power = output - correction;                                      //
        r_power = output + correction;                                      //
                                                                            //
        if (l_power > 100) l_power = 100;                                   //
        if (l_power < -100) l_power = -100;                                 //
        if (r_power > 100) r_power = 100;                                   //
        if (r_power < -100) r_power = -100;                                 //
                                                                            //
        l.spin(vex::forward, l_power, vex::pct);                            // Applies power and correction to left motors
        r.spin(vex::forward, r_power, vex::pct);                            // Applies power and correction to right motors
                                                                            //
        maxErrorSeen = std::fmax(maxErrorSeen, absError);                     // Track peak error magnitude
        currentMetrics.totalAbsError += absError * dt;                      // Accumulate |error| over time for quality metric
        if (!hasSettled && absError < 5.0) {                                // First time entering settling zone
            settledTime = t_now - move_start;                               // Record when we reached ±5mm tolerance
            hasSettled = true;                                              //
        }                                                                   //
        if (hasSettled && absError >= 8.0) {                                // Exited settling band (sign of overshoot/oscillation)
            hasSettled = false;                                             // Signal another crossing occurred
            crossingCount++;                                                // Increment oscillation counter
        }                                                                   //
        e_prev = error;                                                     // Saves current error for the next loop
        t_previous = t_now;                                                 // Saves current time for the next loop
                                                                            //
        if (std::fabs(error) < 5.0) {                                       // Checks if robot is within 5mm of target
            l.stop();                                                       // Engages brakes on the left motors
            r.stop();                                                       // Engages brakes on the right motors
                                                                            //
            currentMetrics.settlingTime = (t_now - move_start);             // Record total settling time
            currentMetrics.maxOvershoot = maxErrorSeen;                      // Store peak error magnitude
            currentMetrics.oscillationCount = crossingCount;                 // Store oscillation count
            history[historyIndex] = currentMetrics;                          // Add to circular buffer
            historyIndex = (historyIndex + 1) % 5;                           // Advance buffer position
            autoTune();                                                      // Run auto-tuning based on this drive
            break;                                                          // Exits the while loop
        }                                                                   //
        if ((t_now - move_start) > max_T) {                                 // Exit if robot cannot reach target in time
            l.stop();                                                       // Stop motors before exiting on timeout
            r.stop();                                                       // Stop motors before exiting on timeout
                                                                            //
            currentMetrics.settlingTime = max_T;                             // Mark as timeout
            currentMetrics.maxOvershoot = maxErrorSeen;                      // Record peak reached
            currentMetrics.oscillationCount = crossingCount;                 // Record oscillations before timeout
            history[historyIndex] = currentMetrics;                          // Store failed attempt
            historyIndex = (historyIndex + 1) % 5;                           //
            autoTune();                                                      // Tune based on timeout behavior
            break;                                                          // Exit the while loop
        }                                                                   //
                                                                            //
        wait(1, vex::msec);                                                 // Brief pause to allow sensor updates
    }                                                                       //
}                                                                           //
//**************************************************************************//