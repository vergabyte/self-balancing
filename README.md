# Self-Balancing Robot (Arduino + MATLAB)

A real-time self-balancing two-wheeled robot using MPU6050 (IMU), Arduino Uno, and optional MATLAB interface for live control logging and plotting.

---

## Features

- MPU6050 sensor fusion using complementary filter
- PID control for dynamic balance
- Optional MATLAB interface via serial port
- Independent PWM motor actuation

---

## Project Structure

```
.
├── Arduino/
│   ├── MPU_calibration/            # Calibrate MPU6050 offsets
│   ├── MPU6050_matlab/             # For serial communication with MATLAB
│   └── self_balancing_Final/       # Final balancing logic (standalone)
├── MATLAB/
│   └── Self_balancing_MATLAB.m     # MATLAB plotting and control script
├── LICENSE
├── README.md
└── .gitignore
```

---

## Setup & Usage

### 1. Hardware Required
- Arduino Uno
- MPU6050 IMU
- Motor driver (e.g., L298N)
- 2 DC motors + wheels
- 7.4V battery or suitable power source

### 2. MPU Calibration
- Upload `MPU_calibration.ino` to Arduino
- Open Serial Monitor to read offsets
- Update offsets in the final sketch

### 3. Optional: MATLAB Interface
- Upload `MPU6050_octave.ino` to Arduino
- Run `Self_balancing_MATLAB.m` in MATLAB
- Ensure COM port and baud rate (`9600`) match

### 4. Final Self-Balancing
- Upload `self_balancing_DC_Final.ino`
- Place robot upright and power it
- System auto-balances using PID

---

## PID Gains

```cpp
kp = 100;
ki = 0.1;
kd = 5;
```

Tune based on motor specs, weight, and power.

---

## Dependencies

### Arduino
- [I2Cdevlib](https://github.com/jrowberg/i2cdevlib) (MPU6050 + I2C support)

### MATLAB
- Tested on MATLAB R2016b+
- Requires Serial communication support

---
