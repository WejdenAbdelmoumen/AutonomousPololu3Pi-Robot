#ifndef AUTONOMOUS_DRIVE_H
#define AUTONOMOUS_DRIVE_H

// Moves the robot forward for a given distance in centimeters using encoders
void move_forward_cm(float cm, int speed);

// Turns the robot left by a given angle (degrees) using the IMU
void turn_left_deg(float degrees, int speed);

// Runs the autonomous driving sequence: 60cm forward, left 90deg, 90cm forward
void run_autonomous_drive(void);

#endif // AUTONOMOUS_DRIVE_H
