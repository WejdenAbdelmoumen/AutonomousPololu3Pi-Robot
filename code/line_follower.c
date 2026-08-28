#include "line_follower.h"
#include <pololu_3pi_2040_robot.h>
#include <pico/stdlib.h>
#include <stdio.h>

void pid_init(pid_controller_t *pid, float kp, float ki, float kd) {
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->integral = 0.0f;
    pid->last_error = 0.0f;
}

void pid_reset(pid_controller_t *pid) {
    pid->integral = 0.0f;
    pid->last_error = 0.0f;
}

float pid_calculate(pid_controller_t *pid, float error) {
    float p_term = pid->kp * error;
    
    // Add to integral with anti-windup (clamp integral term)
    pid->integral += error;
    if (pid->integral > 1000.0f) pid->integral = 1000.0f;
    if (pid->integral < -1000.0f) pid->integral = -1000.0f;
    float i_term = pid->ki * pid->integral;
    
    // Calculate derivative
    float derivative = error - pid->last_error;
    float d_term = pid->kd * derivative;

    pid->last_error = error;
    return p_term + i_term + d_term;
}

int16_t get_line_position(void) {
    line_sensors_read_calibrated();
    uint32_t sum = 0, weighted_sum = 0;

    for (int i = 0; i < 5; i++) {
        uint16_t value = line_sensors_calibrated[i];
        weighted_sum += (uint32_t)value * i * 1000;
        sum += value;
    }
    if (sum == 0) return -1;
    return weighted_sum / sum;
}

bool is_line_detected(void) {
    line_sensors_read_calibrated();
    for (int i = 0; i < 5; i++)
        if (line_sensors_calibrated[i] > 300) return true;
    return false;
}

void follow_line(pid_controller_t *pid, int16_t base_speed, int16_t setpoint) {
    int16_t pos = get_line_position();
    if (pos == -1) {
        // Line lost - search by spinning
        motors_set_speeds(-500, 500);
        return;
    }

    float error = pos - setpoint;
    float correction = pid_calculate(pid, error);
    
    // Scale correction based on speed for smoother control
    float speed_factor = (float)base_speed / 2000.0f;
    correction = correction * speed_factor;

    int16_t left = base_speed + (int16_t)correction;
    int16_t right = base_speed - (int16_t)correction;

    // Limit speeds
    if (left > 6000) left = 6000;
    if (left < -6000) left = -6000;
    if (right > 6000) right = 6000;
    if (right < -6000) right = -6000;

    motors_set_speeds(left, right);
}

void run_line_follower(int16_t base_speed, float kp, float ki, float kd) {
    pid_controller_t pid;
    pid_init(&pid, kp, ki, kd);

    int n = 1, n_turns = 0, n_forward = 0;

    uint32_t start_time = time_us_32();
    uint32_t last_millis = start_time / 1000;
    uint32_t current_millis, elapsed;
    
    // Minimum time delays between conditions (in milliseconds)
    // Adjust these values based on your track measurements
    uint32_t min_time[11] = {
        0,      // C0: initial start
        1000,    // C1: first left turn - wait at least 500ms after start
        500,    // C2: first right turn - wait at least 800ms after C1
        5000,    // C3: second right turn
        4000,    // C4: left turn
        4000,    // C5: left turn
        3000,    // C6: left turn
        3000,   // C7: right turn at doura (white detection)
        3000,    // C8: left turn
        3000,    // C9: right turn
        500     // C10: final forward
    };

    display_fill(0);
    display_text("Line Follow", 0, 0, COLOR_WHITE);
    display_text("Active", 0, 16, COLOR_WHITE);
    display_show();
    sleep_ms(1000);

    while (1) {
        while (1) {
            line_sensors_read_calibrated();

            int black = 0, white = 0;
            for (int i = 0; i < 5; i++) {
                if (line_sensors_calibrated[i] > 700) black++;
                if (line_sensors_calibrated[i] < 200) white++;
            }

            current_millis = time_us_32() / 1000;
            elapsed = current_millis - last_millis;

            char buffer[32];

            // -------- CONDITIONS --------

            if (n == 0 && black == 5 && elapsed >= min_time[0]) {
                move_forward(700);
                sleep_ms(50);
                n++;
                snprintf(buffer, sizeof(buffer), "C0: %lu ms", elapsed);
                display_fill(0);
                display_text(buffer, 0, 0, COLOR_WHITE);
                display_show();
                last_millis = current_millis;
            }

            else if (n == 1 && white >= 4 && elapsed >= min_time[1]) {
                turn_left(900);
                sleep_ms(300);
                n++; n_turns++;
                snprintf(buffer, sizeof(buffer), "C1: %lu ms", elapsed);
                display_fill(0);
                display_text(buffer, 0, 0, COLOR_WHITE);
                display_show();
                last_millis = current_millis;
            }

            else if (n == 2 && white >= 4 && elapsed >= min_time[2]) {
                turn_right(900);
                sleep_ms(200);
                n++; n_turns++;
                snprintf(buffer, sizeof(buffer), "C2: %lu ms", elapsed);
                display_fill(0);
                display_text(buffer, 0, 0, COLOR_WHITE);
                display_show();
                last_millis = current_millis;
            }
            else if(n==3 && white >=4 && elapsed >= min_time[3]) {
                turn_left(900);
                sleep_ms(100);
                n++; n_turns++;
                snprintf(buffer, sizeof(buffer), "C3: %lu ms", elapsed);
                display_fill(0);
                display_text(buffer, 0, 0, COLOR_WHITE);
                display_show();
                last_millis = current_millis;
            }

        

            // -------- PID FOLLOW --------
            else if (is_line_detected()) {
                n_forward++;
                follow_line(&pid, base_speed, 2000);
            }

            // -------- FINISH --------
            // else {
            //     stop_motors();
            //     uint32_t end = time_us_32();
            //     uint32_t total_ms = (end - start_time) / 1000;
            //     display_fill(0);
            //     display_text("Finished!", 0, 0, COLOR_WHITE);
            //     snprintf(buffer, sizeof(buffer), "Time: %lu ms", total_ms);
            //     display_text(buffer, 0, 16, COLOR_WHITE);
            //     snprintf(buffer, sizeof(buffer), "Turns: %d", n_turns);
            //     display_text(buffer, 0, 32, COLOR_WHITE);
            //     snprintf(buffer, sizeof(buffer), "n: %d", n);
            //     display_text(buffer, 0, 48, COLOR_WHITE);
            //     display_show();
            //     return;
            // }

            // Display elapsed time
            display_fill(0);
            snprintf(buffer, sizeof(buffer), "Cond %d Δ%lums", n, elapsed);
            display_text(buffer, 0, 0, COLOR_WHITE);
            display_show();

            sleep_ms(10);
        }
    }
}
void move_forward(int16_t speed) {
    // Limit speed to valid range
    if (speed > 6000) speed = 6000;
    if (speed < 0) speed = 0;
    
    // Set both motors to same speed (forward)
    motors_set_speeds(-speed, speed);
}

void turn_right(int16_t speed) {
    // Limit speed to valid range
    if (speed > 6000) speed = 6000;
    if (speed < 0) speed = 0;
    
    // Right turn: right motor backward, left motor forward
    motors_set_speeds(speed, -speed);
}

void turn_left(int16_t speed) {
    // Limit speed to valid range
    if (speed > 6000) speed = 6000;
    if (speed < 0) speed = 0;
    
    // Left turn: left motor backward, right motor forward
    motors_set_speeds(-speed, speed);
}

void stop_motors(void) {
    motors_set_speeds(0, 0);
}