/**
 * @file pid_controller.h
 * @brief PID制御器ヘッダ
 */

#ifndef PID_CONTROLLER_H
#define PID_CONTROLLER_H

#include <stdbool.h>

typedef struct {
    double kp;
    double ki;
    double kd;
    double integral;
    double prev_error;
    double max_integral;
    double dead_band;
} PIDController;

void pid_init(PIDController *pid, double kp, double ki, double kd,
              double max_integral, double dead_band);

double pid_compute(PIDController *pid, double setpoint, double measured, double dt);

void pid_reset(PIDController *pid);

#endif
