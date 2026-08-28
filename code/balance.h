#ifndef BALANCE_H
#define BALANCE_H

#include <stdint.h>
#include <stdbool.h>
#include <math.h>

/**
 * @brief Run the balance bridge navigation
 * 
 * This function makes the robot:
 * 1. Follow the black line for 25cm (going up the bridge) using IMU for balance
 * 2. Stop for 5 seconds in the middle maintaining balance
 * 3. Continue following the line for 25cm (going down the bridge) using IMU
 * 
 * The IMU is used to detect tilt angle and maintain balance on the bridge
 * 
 * @param base_speed Base motor speed (recommended: 1000-2000)
 * @param kp Proportional gain for line following PID
 * @param ki Integral gain for line following PID
 * @param kd Derivative gain for line following PID
 */
void run_balance_bridge(int16_t base_speed, float kp, float ki, float kd);

#endif // BALANCE_H
