#include "calibration.h"
#include "motors.h"
#include <pololu_3pi_2040_robot.h>
#include <pico/stdlib.h>
#include <stdio.h>

void calibrate_line_sensors(void) {
    // Display calibration message on OLED
    display_fill(0);
    display_text("STAGE 1:", 0, 0, COLOR_WHITE);
    display_text("Calibrating...", 0, 16, COLOR_WHITE);
    display_show();
    
    // Turn on yellow LED to indicate calibration mode
    yellow_led(true);
    
    // Wait a moment before starting
    sleep_ms(1000);
    
    // Perform calibration by rotating the robot in one direction
    // This helps the sensors see both the line and the background
    // Motor speeds range from -6000 to 6000, using moderate speed for calibration
    for (uint16_t i = 0; i < 150; i++) {
        // Calibrate sensors
        line_sensors_calibrate();
        
        // Rotate robot in place (right turn) - speed 1500 is 25% of max
        motors_set_speeds(1500, -1500);
        
        sleep_ms(20);
    }
    
    // Stop motors
    motors_set_speeds(0, 0);
    
    // Turn off LED
    yellow_led(false);
    
    // Display completion message
    display_fill(0);
    display_text("Calibration", 0, 0, COLOR_WHITE);
    display_text("Complete!", 0, 16, COLOR_WHITE);
    display_show();
    
    // Wait a bit to show the message
    sleep_ms(1500);
}

void display_calibration_values(void) {
    char buffer[20];
    
    // Read calibrated sensor values
    line_sensors_read_calibrated();
    
    // Display all sensor values on screen permanently
    display_fill(0);
    display_text("Cal Values:", 0, 0, COLOR_WHITE);
    
    for (int i = 0; i < 5; i++) {
        snprintf(buffer, sizeof(buffer), "S%d: %4u", i, line_sensors_calibrated[i]);
        display_text(buffer, 0, 16 + i * 10, COLOR_WHITE);
    }
    display_show();
}
