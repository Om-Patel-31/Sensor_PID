# VEX V5 Sensor-Based PID Drive System

A complete **PID (Proportional-Integral-Derivative) control system** for VEX V5 robots that uses the inertial measurement unit (IMU) to achieve straight-line autonomous driving with sensor feedback and adaptive tuning.

---

## 📋 Project Overview

This project implements a closed-loop PID controller for precise robot movement. Instead of just spinning motors at fixed power, it:

1. **Reads sensor data** (motor encoders, IMU heading)
2. **Calculates error** (difference between goal and actual position)
3. **Applies PID corrections** (adjusts motor power based on P, I, D terms)
4. **Stabilizes heading** (uses IMU to prevent drifting left/right)
5. **Tracks performance** (measures overshoot, settling time, oscillations)

### Why PID?
- ✅ **Straight driving** - IMU prevents robot from veering despite uneven friction
- ✅ **Smooth acceleration** - D term eliminates jerk and overshoot
- ✅ **Self-healing** - I term recovers from temporary obstacles
- ✅ **Tuneable** - Adjust kP, kI, kD to match your robot's weight/drivetrain

---

## 📁 Project Structure

```
Sensor_PID/
├── src/
│   ├── main.cpp          # Robot initialization & PID gains
│   └── PID.cpp           # Main PID loop & drive() function
├── include/
│   ├── robot.h           # Shared declarations (motors, sensors, gains)
│   └── vex.h             # VEX SDK header
├── Custom Control Systems/
│   ├── basic_pid_logic.txt        # Beginner explanation of PID math
│   ├── basic_odom_logic.txt       # Odometry/position tracking
│   └── basic_curves_logic.txt     # (Future) curved path following
├── PID_Graph/
│   └── PID.html          # Real-time dashboard for PID performance
├── PID_CONCERNS.txt      # Current bugs & fixes needed
└── makefile              # Build configuration
```

---

## 🚀 Quick Start

### 1. **Understanding the System (Read First)**

Start with these files in order:
1. [Custom Control Systems/basic_pid_logic.txt](Custom%20Control%20Systems/basic_pid_logic.txt) - What is PID?
2. [src/main.cpp](src/main.cpp) - Motor & sensor setup
3. [src/PID.cpp](src/PID.cpp) - The actual PID calculations

### 2. **Compile & Run**

```bash
make clean
make
```

### 3. **Test Basic Drive**

Uncomment in [src/main.cpp](src/main.cpp) line 41:
```cpp
drive(100);  // Drive 100mm forward
```

---

## 🎛️ PID Tuning Guide

The three magic numbers that control everything are in [src/main.cpp](src/main.cpp):

| Gain | Current Value | What It Does | Tune It By |
|------|---------------|--------------|-----------|
| **kP** | 0.5 | Strength of correction (bigger = faster response) | ±0.1 at a time |
| **kI** | 0.01 | Removes steady-state error over time | Start very small |
| **kD** | 0.1 | Smooths out overshooting & jerk | 2-3x bigger than kP |

### Tuning Steps:
1. Set kI = 0, kD = 0 (test P-only first)
2. Increase kP until robot oscillates
3. Add kD (3× kP value) to stop oscillation
4. Add small kI if robot doesn't reach target exactly

---

## 🐛 Known Issues & Fixes

### **CRITICAL BUG #1: Steering Exceeds Motor Limits**
**Location:** [src/PID.cpp](src/PID.cpp) (steering correction)

**Problem:** When output power is already near 100%, adding steering correction causes one motor to exceed 100% power limit, breaking the steering logic.

**Current (Wrong):**
```cpp
output = (kP * error) + (kI * i) + (kD * d);
if (output > 100) output = 100;
l.spin(vex::forward, output - correction, vex::pct);  // Can exceed 100!
r.spin(vex::forward, output + correction, vex::pct);
```

**Fixed:**
```cpp
output = (kP * error) + (kI * i) + (kD * d);
double l_power = output - correction;
double r_power = output + correction;
if (l_power > 100) l_power = 100;
if (l_power < -100) l_power = -100;
if (r_power > 100) r_power = 100;
if (r_power < -100) r_power = -100;
l.spin(vex::forward, l_power, vex::pct);
r.spin(vex::forward, r_power, vex::pct);
```

---

### **CRITICAL BUG #2: No Timeout on Loop**
**Location:** [src/PID.cpp](src/PID.cpp) while loop

**Problem:** If robot gets stuck or sensors fail, the while loop runs forever, preventing the program from moving to the next command.

**Fix:** Add timeout check (already exists in code as `max_T = 5000.0` ms):
```cpp
if ((Brain.Timer.time() - t_start) > max_T) {
    break;  // Stop after 5 seconds
}
```

---

### **CRITICAL BUG #3: Derivative Spikes on First Loop**
**Location:** [src/PID.cpp](src/PID.cpp) line ~49

**Problem:** First iteration calculates huge derivative because `e_prev` starts at zero. This causes violent initial jerking.

**Fix:**
```cpp
static bool first_iteration = true;
if (first_iteration) {
    d = 0;
    first_iteration = false;
} else {
    d = (error - e_prev) / dt;
}
e_prev = error;
```

---

### **MEDIUM PRIORITY: Derivative Noise**
**Location:** Derivative term in [src/PID.cpp](src/PID.cpp)

**Problem:** Sensor noise gets amplified by the D term, causing jitter.

**Fix:** Low-pass filter the derivative:
```cpp
double d_raw = (error - e_prev) / dt;
d = 0.7 * d + 0.3 * d_raw;  // Smoothed derivative
d_prev = d;
```

See [PID_CONCERNS.txt](PID_CONCERNS.txt) for the complete list of issues and fixes.

---

## 👀 Monitoring Performance: PID Dashboard

The [PID_Graph/](PID_Graph/) folder contains a real-time visualization dashboard.

**To use it:**
1. Your code must log or send PID data (currently in placeholder state)
2. Open [PID_Graph/PID.html](PID_Graph/PID.html) in a browser
3. Watch graphs of error, output power, and motor speeds in real-time

**What it tracks:**
- Error over time (gap between target & actual position)
- P, I, D individual contributions
- Motor power output
- IMU heading correction

---

## 📊 Auto-Tuning Metrics

The system automatically measures performance with these metrics (see [src/PID.cpp](src/PID.cpp)):

```cpp
struct PerfMetrics {
    double maxOvershoot;      // How far past target (mm)
    double settlingTime;      // Time to reach ±5mm steady state
    double oscillationCount;  // # of times error crosses zero
    double totalAbsError;     // Sum of all errors
};
```

These are stored in a circular buffer of 5 drives, allowing you to track tuning improvements over time.

---

## 🔧 Hardware Setup

**Required:**
- VEX V5 Brain
- 4 motors (left front, left back, right front, right back) on ports 1-4
- Inertial sensor (IMU) on port 1

**Current Configuration (in [src/main.cpp](src/main.cpp)):**
```cpp
vex::inertial IMU(PORT1, right);
vex::motor_group l(l_f, l_b);    // Left motors grouped together
vex::motor_group r(r_f, r_b);    // Right motors grouped together
```

---

## 📚 Core Concepts Explained

### **Error (e_t)**
The gap between where you want to be and where you actually are:
```
error = setpoint - current_position
```

### **Proportional Term (P)**
Pushes back based on current error size:
```
P = kP × error
```
_Bigger error → bigger push. Simple but causes overshoot._

### **Integral Term (I)**
Removes steady-state error by accumulating error over time:
```
I = kI × (sum of all past errors)
```
_Builds up slowly until error is gone. But watch out for windup!_

### **Derivative Term (D)**
Predicts future error by looking at how fast it's changing:
```
D = kD × (rate of error change)
```
_Slows you down before you hit the target. Prevents overshoot._

### **Final Output**
```
motor_power = (kP × error) + (kI × i) + (kD × d)
```

---

## 🎯 Next Steps & Future Work

- [ ] Fix the three critical bugs in [PID_CONCERNS.txt](PID_CONCERNS.txt)
- [ ] Implement derivative filtering to reduce noise
- [ ] Connect dashboard to live PID data logging
- [ ] Add curved path following (see [Custom Control Systems/basic_curves_logic.txt](Custom%20Control%20Systems/basic_curves_logic.txt))
- [ ] Add odometry calibration routine
- [ ] Implement automatic PID tuning via performance metrics

---

## 📖 External Resources

- **VEX V5 C++ API**: https://api.vexrobotics.com
- **PID Control Basics**: https://en.wikipedia.org/wiki/Proportional%E2%80%93integral%E2%80%93derivative_controller
- **Motor Encoders**: Use `motor.position(degrees)` to measure rotation

---

## 💡 Tips for Success

✅ **DO:**
- Test one thing at a time (change only kP first)
- Log data frequently (`Brain.Screen.print()`) for debugging
- Use the timeout to prevent infinite loops
- Clamp motor power to ±100% before sending to motors

❌ **DON'T:**
- Set kI too high (causes overshoot/oscillation)
- Forget to calibrate IMU (`IMU.calibrate()`)
- Change motor ports without updating code
- Run PID without the timeout safety check

---

## 📝 Questions?

Refer to the files in [Custom Control Systems/](Custom%20Control%20Systems/) for detailed explanations of each subsystem. Start with [basic_pid_logic.txt](Custom%20Control%20Systems/basic_pid_logic.txt).
