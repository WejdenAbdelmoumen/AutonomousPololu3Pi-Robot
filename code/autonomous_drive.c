#include "autonomous_drive.h"
#include <stdio.h>
#include <pico/stdlib.h>
#include <pololu_3pi_2040_robot.h>
#include <imu.h>
#include <math.h>
#include "hardware/pio.h"
#include "quadrature_encoder.pio.h"

// Encoder pins
#define LEFT_ENCODER_PIN_A 12
#define LEFT_ENCODER_PIN_B 13
#define RIGHT_ENCODER_PIN_A 8
#define RIGHT_ENCODER_PIN_B 9

// Wheel specifications 
#define WHEEL_DIAMETER_M 0.03175  // 3.175 cm
#define COUNTS_PER_REVOLUTION 358.3
#define PI 3.14159265359

// PIO and state machine configuration
static PIO pio = pio0;
static uint sm_left = 0;
static uint sm_right = 1;
static bool encoders_initialized = false;

// IMU for turning
static imu_inst_t imu_instance;
static axes_data_t gyro_data;
static bool imu_initialized = false;

// Initialize encoders using PIO
void init_encoders(void) {
    if (encoders_initialized) return;
    
    // Load PIO program
    uint offset = pio_add_program(pio, &quadrature_encoder_program);
    
    // Initialize left encoder (state machine 0)
    quadrature_encoder_program_init(pio, sm_left, LEFT_ENCODER_PIN_A, offset);
    
    // Initialize right encoder (state machine 1)  
    quadrature_encoder_program_init(pio, sm_right, RIGHT_ENCODER_PIN_A, offset);
    
    encoders_initialized = true;
}

// Convert encoder counts to distance
float angle_to_distance(int32_t encoder_counts) {
    float revolutions = encoder_counts / COUNTS_PER_REVOLUTION;
    return revolutions * PI * WHEEL_DIAMETER_M;
}

void move_forward_cm(float cm, int speed) {
    float target_distance_m = cm / 100.0f;  // Convert cm to meters
    
    // Get starting encoder counts
    int32_t cycle_start_left = quadrature_encoder_get_count(pio, sm_left);
    int32_t cycle_start_right = quadrature_encoder_get_count(pio, sm_right);
    
    // Start driving forward (account for motor flip from main.c)
    motors_set_speeds(speed, speed);
    
    // Drive until target distance reached
    while (true) {
        // Read current encoder counts
        int32_t left_count = quadrature_encoder_get_count(pio, sm_left);
        int32_t right_count = quadrature_encoder_get_count(pio, sm_right);
        
        // Calculate distance traveled in this cycle
        int32_t left_delta = -(left_count - cycle_start_left);
        int32_t right_delta = -(right_count - cycle_start_right);
        float left_distance = angle_to_distance(left_delta);
        float right_distance = angle_to_distance(right_delta);
        
        // Average distance
        float avg_distance = (left_distance + right_distance) / 2.0f;
        
        // Check if target reached
        if (avg_distance >= target_distance_m) {
            break;
        }
        
        sleep_ms(10);  // Check at 100Hz
    }
    
    // Stop motors
    motors_set_speeds(0, 0);
}

void turn_left_deg(float degrees, int speed) {
    // Initialize IMU if needed
    if (!imu_initialized) {
        imu_init(&imu_instance);
        imu_initialized = true;
    }
    
    // Initialize gyro integration variables
    float previous_instant = time_us_64() * 1.0e-6;
    imu_read_gyro(&imu_instance, &gyro_data);
    float previous_gyro_z = gyro_data.z;
    float yaw = 0.0f;
    
    // Start turning 
    motors_set_speeds(-speed, speed); // Left turn 

    // Turn until target angle reached
    while (fabsf(yaw) < degrees) {
        // Update yaw angle using trapezoidal integration
        float now = time_us_64() * 1.0e-6;
        imu_read_gyro(&imu_instance, &gyro_data);
        float interval = now - previous_instant;
        float delta_z = (gyro_data.z + previous_gyro_z) / 2.0f;
        yaw += delta_z * interval;
        previous_instant = now;
        previous_gyro_z = gyro_data.z;
        
        sleep_ms(5);
    }
    
    // Stop motors
    motors_set_speeds(0, 0);
}

void run_autonomous_drive(void) {
    // Initialize encoders
    init_encoders();
    
    // Display sequence start
    display_fill(0);
    display_text("Moving 60cm...", 0, 0, COLOR_WHITE);
    display_show();
    
    // Move forward 60cm
    move_forward_cm(50.0f, 1500);
    sleep_ms(500);
    
    // Display turning
    display_fill(0);
    display_text("Turning left...", 0, 0, COLOR_WHITE);
    display_show();
    
    // Turn left 90 degrees
    turn_left_deg(70.0f, 300);
    sleep_ms(500);
    
    // Display second movement
    display_fill(0);
    display_text("Moving 90cm...", 0, 0, COLOR_WHITE);
    display_show();
    
    // Move forward 90cm
    move_forward_cm(90.0f, 1500);
    sleep_ms(100);
}
