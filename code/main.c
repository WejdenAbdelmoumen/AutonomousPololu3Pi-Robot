#include <stdio.h>
#include <pico/stdlib.h>
#include <pololu_3pi_2040_robot.h>
#include "calibration.h"
#include "line_follower.h"
#include "balance.h"
#include "autonomous_drive.h"

int main()
{
    // Initialize standard I/O
    stdio_init_all();
    
    // Initialize robot hardware
    display_init();
    display_set_font(font_8x16);
    motors_init();
    motors_flip_left(true);  // Flip left motor direction for correct rotation
    rgb_leds_init();
    // Encoders will be initialized in autonomous_drive.c when needed
    
    // Perform calibration (Stage 1)
    calibrate_line_sensors();
    
    // Display: 3-button interface (A, B, C available)
    display_fill(0);
    display_text("A: Line Follow", 0, 0, COLOR_WHITE);
    display_text("B: Sensors", 0, 16, COLOR_WHITE);
    display_text("C: Autonomous", 0, 32, COLOR_WHITE);
    display_text("Hold C: Balance", 0, 48, COLOR_WHITE);
    display_show();
    
    // Wait indefinitely for button press
    enum {MODE_LINE_FOLLOW, MODE_SENSORS, MODE_AUTONOMOUS, MODE_BALANCE} selected_mode;
    while (1) {
        if (button_a_is_pressed()) {
            // Wait for button release
            while (button_a_is_pressed()) {
                sleep_ms(10);
            }
            selected_mode = MODE_LINE_FOLLOW;
            break;
        }
        if (button_b_is_pressed()) {
            // Wait for button release
            while (button_b_is_pressed()) {
                sleep_ms(10);
            }
            selected_mode = MODE_SENSORS;
            break;
        }
        if (button_c_is_pressed()) {
            // Check if held for 1 second = balance mode
            int hold_count = 0;
            while (button_c_is_pressed() && hold_count < 20) { // 20 * 50ms = 1 second
                sleep_ms(50);
                hold_count++;
            }
            
            if (hold_count >= 20) {
                // Held for 1+ seconds = balance mode
                while (button_c_is_pressed()) sleep_ms(10); // Wait for release
                selected_mode = MODE_BALANCE;
            } else {
                // Quick press = autonomous mode
                selected_mode = MODE_AUTONOMOUS;
            }
            break;
        }
        sleep_ms(50);
    }
    
    // Execute selected mode
    switch (selected_mode) {
        case MODE_LINE_FOLLOW:
            {
                // Start time counting
                uint32_t start_time = time_us_32();
                
                // Display start message
                display_fill(0);
                display_text("Line Follow", 0, 0, COLOR_WHITE);
                display_text("16s -> Auto", 0, 16, COLOR_WHITE);
                display_show();
                sleep_ms(1000);
                
                // Run timed line following (16 seconds minimum)
                bool time_expired = false;
                uint32_t current_time = time_us_32();
                
                // Initialize PID controller for inline line following
                pid_controller_t pid = {0};
                pid_init(&pid, 1.5f, 0.0f, 1.0f);
                
                // Timed line following loop
                while (!time_expired) {
                    current_time = time_us_32();
                    uint32_t elapsed_ms = (current_time - start_time) / 1000;
                    
                    // Check if 17 seconds have elapsed (original condition)
                    if (elapsed_ms >= 17000) {
                        time_expired = true;
                        break;
                    }
                    
                    // Read line sensors
                    line_sensors_read_calibrated();
                    
                    // Check for early autonomous trigger: all sensors white AND >= 15 seconds
                    if (elapsed_ms >= 10000) {
                        bool all_white = true;
                        for (int i = 0; i < 5; i++) {
                            if (line_sensors_calibrated[i] > 200) {  // If any sensor reads above 200, it's not white
                                all_white = false;
                                break;
                            }
                        }
                        
                        if (all_white) {
                            time_expired = true;
                            // Display early trigger message
                            display_fill(0);
                            display_text("White Area!", 0, 0, COLOR_WHITE);
                            display_text("Early Switch", 0, 16, COLOR_WHITE);
                            char time_msg[20];
                            snprintf(time_msg, sizeof(time_msg), "at %lu.%03lu s", 
                                    elapsed_ms / 1000, elapsed_ms % 1000);
                            display_text(time_msg, 0, 32, COLOR_WHITE);
                            display_show();
                            sleep_ms(1500);
                            break;
                        }
                    }
                    
                    // Calculate line position
                    int32_t position = get_line_position();
                    
                    // Calculate PID correction (error = position - setpoint, where setpoint is 2000 for center)
                    float error = position - 2000.0f;
                    float correction = pid_calculate(&pid, error);
                    
                    // Apply motor speeds with correction
                    int16_t left_speed = 1700 + (int16_t)correction;
                    int16_t right_speed = 1700 - (int16_t)correction;
                    
                    // Limit speeds
                    if (left_speed > 3000) left_speed = 3000;
                    if (left_speed < -3000) left_speed = -3000;
                    if (right_speed > 3000) right_speed = 3000;
                    if (right_speed < -3000) right_speed = -3000;
                    
                    motors_set_speeds(left_speed, right_speed);
                    
                    sleep_ms(10); // 100Hz control loop
                }
                
                // Stop motors
                motors_set_speeds(0, 0);
                
                // Calculate total elapsed time
                uint32_t end_time = time_us_32();
                uint32_t total_elapsed_ms = (end_time - start_time) / 1000;
                
                // Display transition message
                display_fill(0);
                display_text("16s Reached!", 0, 0, COLOR_WHITE);
                display_text("Starting", 0, 16, COLOR_WHITE);
                display_text("Autonomous...", 0, 32, COLOR_WHITE);
                display_show();
                sleep_ms(2000);
                
                // Launch autonomous mode
                run_autonomous_drive();
                
                // Calculate final total elapsed time (including autonomous mode)
                uint32_t final_end_time = time_us_32();
                uint32_t final_total_ms = (final_end_time - start_time) / 1000;
                
                // Display final completion with total mission time
                display_fill(0);
                display_text("MISSION", 0, 0, COLOR_WHITE);
                display_text("COMPLETED!", 0, 16, COLOR_WHITE);
                char time_buffer[20];
                snprintf(time_buffer, sizeof(time_buffer), "Total: %lu.%03lu s", 
                        final_total_ms / 1000, final_total_ms % 1000);
                display_text(time_buffer, 0, 32, COLOR_WHITE);
                
                // Show breakdown: line follow time vs autonomous time
                uint32_t autonomous_time_ms = final_total_ms - total_elapsed_ms;
                char breakdown_buffer[20];
                snprintf(breakdown_buffer, sizeof(breakdown_buffer), "Line:%lu Auto:%lu", 
                        total_elapsed_ms / 1000, autonomous_time_ms / 1000);
                display_text(breakdown_buffer, 0, 48, COLOR_WHITE);
                display_show();
                
                // Keep display visible for longer
                sleep_ms(5000);
            }
            break;
            
        case MODE_SENSORS:
            // Continuously display updated sensor values
            {
                char buffer[20];
                while (1) {
                    // Read current calibrated sensor values
                    line_sensors_read_calibrated();
                    
                    // Update display with current values
                    display_fill(0);
                    display_text("Sensors:", 0, 0, COLOR_WHITE);
                    
                    for (int i = 0; i < 5; i++) {
                        snprintf(buffer, sizeof(buffer), "%d:%4u", i, line_sensors_calibrated[i]);
                        display_text(buffer, 0, 12 + i * 10, COLOR_WHITE);
                    }
                    display_show();
                    
                    sleep_ms(100);  // Update every 100ms
                }
            }
            break;
            
        case MODE_AUTONOMOUS:
            // Run autonomous driving sequence (50cm → 80° left → 90cm)
            run_autonomous_drive();
            break;
            
        case MODE_BALANCE:
            // Run balance bridge mode
            // Parameters: base_speed=2000, kp=1.0, ki=0.0, kd=0.5
            run_balance_bridge(2000, 1.0f, 0.0f, 0.5f);
            break;
    }
    
    return 0;
}
