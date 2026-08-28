#ifndef LINE_FOLLOWER_H
#define LINE_FOLLOWER_H

#include <stdint.h>
#include <stdbool.h>

/**
 * @brief PID controller parameters for line following
 */
typedef struct {
    float kp;          // Proportional gain
    float ki;          // Integral gain
    float kd;          // Derivative gain
    float integral;    // Accumulated integral error
    float last_error;  // Previous error for derivative calculation
} pid_controller_t;

/**
 * @brief Initialize the PID controller with default gains
 * 
 * @param pid Pointer to the PID controller structure
 * @param kp Proportional gain
 * @param ki Integral gain
 * @param kd Derivative gain
 */
void pid_init(pid_controller_t *pid, float kp, float ki, float kd);

/**
 * @brief Reset the PID controller state (integral and last error)
 * 
 * @param pid Pointer to the PID controller structure
 */
void pid_reset(pid_controller_t *pid);

/**
 * @brief Calculate PID output based on current error
 * 
 * @param pid Pointer to the PID controller structure
 * @param error Current error (position - setpoint)
 * @return float PID correction value
 */
float pid_calculate(pid_controller_t *pid, float error);

/**
 * @brief Get the line position from calibrated sensors
 * 
 * @return int16_t Position value from 0 (far left) to 4000 (far right)
 *                 Center position is 2000
 *                 Returns -1 if no line detected
 */
int16_t get_line_position(void);

/**
 * @brief Check if the line is currently detected by any sensor
 * 
 * @return true if line is detected, false otherwise
 */
bool is_line_detected(void);

/**
 * @brief Follow the line using PID control
 * 
 * @param pid Pointer to the PID controller structure
 * @param base_speed Base speed for both motors (0 to 6000)
 * @param setpoint Target position (usually 2000 for center)
 */
void follow_line(pid_controller_t *pid, int16_t base_speed, int16_t setpoint);

/**
 * @brief Run the line follower in a loop until line is lost
 * 
 * @param base_speed Base speed for both motors (0 to 6000)
 * @param kp Proportional gain
 * @param ki Integral gain
 * @param kd Derivative gain
 */
void run_line_follower(int16_t base_speed, float kp, float ki, float kd);

/**
 * @brief Run line follower with bridge detection
 * Returns true when bridge is detected (angle > threshold)
 * 
 * @param base_speed Base speed for both motors (0 to 6000)
 * @param kp Proportional gain
 * @param ki Integral gain
 * @param kd Derivative gain
 * @param imu_inst Pointer to IMU instance for angle detection
 * @return true if bridge detected, false if line lost
 */
bool run_line_follower_with_bridge_detection(int16_t base_speed, float kp, float ki, float kd, void *imu_inst);

/**
 * @brief Move forward at specified speed
 * 
 * @param speed Motor speed (0 to 6000)
 */
void move_forward(int16_t speed);

/**
 * @brief Turn right in place
 * 
 * @param speed Turning speed (0 to 6000)
 */
void turn_right(int16_t speed);

/**
 * @brief Turn left in place
 * 
 * @param speed Turning speed (0 to 6000)
 */
void turn_left(int16_t speed);

/**
 * @brief Stop both motors
 */
void stop_motors(void);

#endif // LINE_FOLLOWER_H
