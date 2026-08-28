#include "balance.h"
#include "line_follower.h"
#include <pololu_3pi_2040_robot.h>
#include <imu.h>
#include <pico/stdlib.h>
#include <stdio.h>
#include <math.h>
#include "hardware/pio.h"
#include "quadrature_encoder.pio.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

// Encoder pins (from Pololu 3pi+ 2040 specification)
#define LEFT_ENCODER_PIN_A 12
#define LEFT_ENCODER_PIN_B 13
#define RIGHT_ENCODER_PIN_A 8
#define RIGHT_ENCODER_PIN_B 9

// Encoder and wheel constants
#define WHEEL_DIAMETER_M 0.03175f  // 3.175 cm wheel diameter
#define COUNTS_PER_REVOLUTION 358.3f  // 12 counts/rev * 29.86 gear ratio
#define TARGET_DISTANCE_M 0.25f  // 25 cm target distance

// Balance control constants
#define BALANCE_KP 40.0f    // Proportional gain for balance
#define BALANCE_KD 2.0f     // Derivative gain for balance
#define ANGLE_RATE_RATIO 0.996f  // Complementary filter ratio
#define BRIDGE_ANGLE_THRESHOLD 5.0f  // Degrees to detect bridge

// PIO state machines for encoders
static PIO pio = pio0;
static uint sm_left = 0;
static uint sm_right = 1;

/**
 * Initialize encoders using PIO
 */
static void init_encoders(void) {
    // Load PIO program for left encoder
    uint offset = pio_add_program(pio, &quadrature_encoder_program);
    quadrature_encoder_program_init(pio, sm_left, LEFT_ENCODER_PIN_A, 0);
    
    // Load PIO program for right encoder
    quadrature_encoder_program_init(pio, sm_right, RIGHT_ENCODER_PIN_A, 0);
}

/**
 * Converts encoder counts to distance in meters
 */
static float counts_to_distance(int32_t encoder_counts) {
    float revolutions = encoder_counts / COUNTS_PER_REVOLUTION;
    return revolutions * M_PI * WHEEL_DIAMETER_M;
}

void run_balance_bridge(int16_t base_speed, float kp, float ki, float kd) {
    // Initialize encoders
    init_encoders();
    
    // Initialize IMU
    imu_inst_t imu_inst;
    imu_init(&imu_inst);
    
    // Initialize PID for line following
    pid_controller_t line_pid;
    pid_init(&line_pid, kp, ki, kd);
    
    // Display starting message
    display_fill(0);
    display_text("Auto Bridge", 0, 0, COLOR_WHITE);
    display_text("w/ Encoders", 0, 16, COLOR_WHITE);
    display_show();
    sleep_ms(1000);
    
    // IMU variables
    axes_data_t accel_data;
    axes_data_t gyro_data;
    float angle = 0;
    float angle_rate = 0;
    
    // Calibrate IMU initial angle
    imu_read_gyro(&imu_inst, &gyro_data);
    imu_read_acc(&imu_inst, &accel_data);
    angle = atan2f(accel_data.z, accel_data.x) * 180.0f / M_PI;
    
    uint32_t start_time = time_us_32();
    uint32_t phase_start_time = start_time;
    bool bridge_detected = false;
    int phase = 1; // 1=fast approach, 2=going up (25cm), 3=stop 5s, 4=going down (25cm)
    
    // Encoder starting positions for distance measurement
    int32_t phase_start_left = 0;
    int32_t phase_start_right = 0;
    
    display_fill(0);
    display_text("Phase 1", 0, 0, COLOR_WHITE);
    display_text("Fast: 2000", 0, 16, COLOR_WHITE);
    display_show();
    
    char buffer[32];
    
    // Main control loop
    while (1) {
        // Update IMU
        imu_read_gyro(&imu_inst, &gyro_data);
        imu_read_acc(&imu_inst, &accel_data);
        
        float accel_angle = atan2f(accel_data.z, accel_data.x) * 180.0f / M_PI;
        angle_rate = gyro_data.y;
        angle = ANGLE_RATE_RATIO * (angle + angle_rate * 0.01f) + (1 - ANGLE_RATE_RATIO) * accel_angle;
        
        uint32_t current_time = time_us_32();
        
        // Read encoder counts
        int32_t left_count = quadrature_encoder_get_count(pio, sm_left);
        int32_t right_count = quadrature_encoder_get_count(pio, sm_right);
        
        // PHASE 1: Fast approach at speed 2000 until angle detected
        if (phase == 1) {
            if (fabsf(angle) > BRIDGE_ANGLE_THRESHOLD) {
                bridge_detected = true;
                phase = 2;
                phase_start_time = current_time;
                // Record starting encoder positions for Phase 2
                phase_start_left = left_count;
                phase_start_right = right_count;
                display_fill(0);
                display_text("BRIDGE!", 0, 0, COLOR_WHITE);
                snprintf(buffer, sizeof(buffer), "Angle: %.1f", angle);
                display_text(buffer, 0, 16, COLOR_WHITE);
                display_show();
                sleep_ms(300);
            } else {
                // Fast line following at speed 2000
                if (is_line_detected()) {
                    follow_line(&line_pid, base_speed, 2000); // base_speed = 2000
                } else {
                    motors_set_speeds(0, 0);
                    display_fill(0);
                    display_text("Line Lost", 0, 0, COLOR_WHITE);
                    display_text("Phase 1", 0, 16, COLOR_WHITE);
                    display_show();
                    return;
                }
            }
        }
        
        // PHASE 2: Going up bridge - 25cm using encoders
        else if (phase == 2) {
            // Calculate distance traveled since phase started
            int32_t left_delta = -(left_count - phase_start_left);
            int32_t right_delta = -(right_count - phase_start_right);
            float left_dist = counts_to_distance(left_delta);
            float right_dist = counts_to_distance(right_delta);
            float avg_dist = (left_dist + right_dist) / 2.0f;
            
            if (avg_dist < TARGET_DISTANCE_M) {
                display_fill(0);
                display_text("Phase 2: UP", 0, 0, COLOR_WHITE);
                snprintf(buffer, sizeof(buffer), "%.2f / %.2fm", avg_dist, TARGET_DISTANCE_M);
                display_text(buffer, 0, 16, COLOR_WHITE);
                snprintf(buffer, sizeof(buffer), "Angle: %.1f", angle);
                display_text(buffer, 0, 32, COLOR_WHITE);
                display_show();
                
                if (is_line_detected()) {
                    follow_line(&line_pid, 600, 2000);
                } else {
                    motors_set_speeds(0, 0);
                    display_fill(0);
                    display_text("Line Lost", 0, 0, COLOR_WHITE);
                    display_text("Phase 2", 0, 16, COLOR_WHITE);
                    display_show();
                    return;
                }
            } else {
                // Transition to Phase 3
                phase = 3;
                phase_start_time = current_time;
                motors_set_speeds(0, 0);
            }
        }
        
        // PHASE 3: Stop for 5 seconds and balance
        else if (phase == 3) {
            uint32_t elapsed_ms = (current_time - phase_start_time) / 1000;
            
            if (elapsed_ms < 5000) {
                uint32_t remaining_sec = (5000 - elapsed_ms) / 1000;
                display_fill(0);
                display_text("Phase 3: STOP", 0, 0, COLOR_WHITE);
                snprintf(buffer, sizeof(buffer), "Wait: %lu s", remaining_sec + 1);
                display_text(buffer, 0, 16, COLOR_WHITE);
                snprintf(buffer, sizeof(buffer), "Angle: %.1f", angle);
                display_text(buffer, 0, 32, COLOR_WHITE);
                display_show();
                
                // Apply balance correction to stay stable
                float balance_correction = BALANCE_KP * angle + BALANCE_KD * angle_rate;
                int16_t balance_speed = (int16_t)(balance_correction * 0.5f);
                
                // Limit balance speed
                if (balance_speed > 1000) balance_speed = 1000;
                if (balance_speed < -1000) balance_speed = -1000;
                
                motors_set_speeds(balance_speed, balance_speed);
            } else {
                // Transition to Phase 4
                phase = 4;
                phase_start_time = current_time;
                // Record starting encoder positions for Phase 4
                phase_start_left = left_count;
                phase_start_right = right_count;
                pid_reset(&line_pid);
            }
        }
        
        // PHASE 4: Going down bridge - 25cm using encoders
        else if (phase == 4) {
            // Calculate distance traveled since phase started
            int32_t left_delta = -(left_count - phase_start_left);
            int32_t right_delta = -(right_count - phase_start_right);
            float left_dist = counts_to_distance(left_delta);
            float right_dist = counts_to_distance(right_delta);
            float avg_dist = (left_dist + right_dist) / 2.0f;
            
            if (avg_dist < TARGET_DISTANCE_M) {
                display_fill(0);
                display_text("Phase 4: DOWN", 0, 0, COLOR_WHITE);
                snprintf(buffer, sizeof(buffer), "%.2f / %.2fm", avg_dist, TARGET_DISTANCE_M);
                display_text(buffer, 0, 16, COLOR_WHITE);
                snprintf(buffer, sizeof(buffer), "Angle: %.1f", angle);
                display_text(buffer, 0, 32, COLOR_WHITE);
                display_show();
                
                if (is_line_detected()) {
                    follow_line(&line_pid, 600, 2000);
                } else {
                    motors_set_speeds(0, 0);
                    display_fill(0);
                    display_text("Line Lost", 0, 0, COLOR_WHITE);
                    display_text("Phase 4", 0, 16, COLOR_WHITE);
                    display_show();
                    return;
                }
            } else {
                // Bridge complete!
                motors_set_speeds(0, 0);
                
                uint32_t total_time = (current_time - start_time) / 1000;
                display_fill(0);
                display_text("COMPLETE!", 0, 0, COLOR_WHITE);
                snprintf(buffer, sizeof(buffer), "Time: %lu ms", total_time);
                display_text(buffer, 0, 16, COLOR_WHITE);
                display_show();
                
                sleep_ms(3000);
                return;
            }
        }
        
        sleep_ms(10);
    }
}
