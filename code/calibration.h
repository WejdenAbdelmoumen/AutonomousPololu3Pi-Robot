#ifndef CALIBRATION_H
#define CALIBRATION_H

#include <stdint.h>
#include <stdbool.h>

/**
 * @brief Calibrate the line sensors by rotating the robot in place
 * 
 * This function rotates the robot in place while reading the line sensors
 * to establish minimum and maximum values for each sensor. This is essential
 * for accurate line detection during Stage 2 (Follow).
 * 
 * The function will:
 * - Display status on OLED
 * - Use yellow LED to indicate calibration mode
 * - Rotate in one direction to sweep sensors across line
 * - Wait for Button A press to start the challenge
 */
void calibrate_line_sensors(void);

/**
 * @brief Display the current calibrated sensor values on the OLED
 * 
 * Useful for debugging and verifying calibration quality.
 * Shows all 5 sensor readings for 3 seconds.
 */
void display_calibration_values(void);

#endif // CALIBRATION_H
