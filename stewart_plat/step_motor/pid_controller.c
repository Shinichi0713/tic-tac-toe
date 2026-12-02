/**
 * @file pid_controller.c
 * @brief PID制御器実装
 */

#include "pid_controller.h"
#include <math.h>

void pid_init(PIDController *pid, double kp, double ki, double kd,
              double max_integral, double dead_band) {
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->integral = 0.0;
    pid->prev_error = 0.0;
    pid->max_integral = max_integral;
    pid->dead_band = dead_band;
}

double pid_compute(PIDController *pid, double setpoint, double measured, double dt) {
    double error = setpoint - measured;

    if (fabs(error) < pid->dead_band) {
        error = 0.0;
    }

    pid->integral += error * dt;
    if (pid->integral > pid->max_integral) {
        pid->integral = pid->max_integral;
    }
    if (pid->integral < -pid->max_integral) {
        pid->integral = -pid->max_integral;
    }

    double derivative = (error - pid->prev_error) / dt;
    pid->prev_error = error;

    return pid->kp * error + pid->ki * pid->integral + pid->kd * derivative;
}

void pid_reset(PIDController *pid) {
    pid->integral = 0.0;
    pid->prev_error = 0.0;
}
