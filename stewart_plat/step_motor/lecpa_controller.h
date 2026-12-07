/**
 * @file lecpa_controller.h
 * @brief LECPAシリーズ電動アクチュエータ制御システム ヘッダ
 *
 * 構成:
 *   - 4軸LECPAシリーズ電動シリンダ
 *   - BNO055 IMU（I2C）
 *   - RS485 Modbus（各軸位置モニタリング）
 *   - EKF姿勢推定
 *   - PID傾き制御 + ストローク均等化
 *
 * 対応ハードウェア:
 *   - SMC LECPAシリーズ（LECPAN1等）
 *   - Raspberry Pi 4（GPIO / I2C / RS485-USB）
 *   - BNO055（I2Cアドレス0x28）
 */

#ifndef LECPA_CONTROLLER_H
#define LECPA_CONTROLLER_H

#include <stdbool.h>
#include <stdint.h>

/* ============================================================================
 * システム定数
 * ============================================================================ */

#define NUM_AXES            4
#define CONTROL_HZ          100         /* 制御周波数 100Hz */
#define CONTROL_PERIOD_MS   (1000 / CONTROL_HZ)
#define CONTROL_PERIOD_S    (1.0 / CONTROL_HZ)
#define BIAS_PERIOD_MS      500         /* ストローク均等化周期 */
#define BIAS_PERIOD_CYCLES  (BIAS_PERIOD_MS / CONTROL_PERIOD_MS)

/* 機械パラメータ */
#define LEAD_MM             5.0         /* ボールねじリード mm/rev */
#define STEPS_PER_REV       200         /* 1rev = 200パルス */
#define MM_PER_STEP         (LEAD_MM / STEPS_PER_REV)

/* テーブル幾何 */
#define TABLE_WIDTH_MM      500.0       /* 左右シリンダ間距離 */
#define TABLE_DEPTH_MM      400.0       /* 前後シリンダ間距離 */

/* 制御リミット */
#define MAX_STEPS_PER_CYCLE 50          /* 1周期あたり最大パルス数 */
#define PULSE_INTERVAL_US   100         /* パルス間隔 μs */
#define STROKE_LIMIT_MM     200.0       /* シリンダストローク限界 */
#define WARNING_MM          160.0       /* 警告閾値 */

/* PIDゲイン */
#define PID_KP              40.0
#define PID_KI              4.0
#define PID_KD              8.0
#define PID_MAX_I           150.0
#define PID_DEAD_BAND       0.15        /* deg */

/* ストローク均等化 */
#define K_BIAS              0.12
#define BIAS_DEAD_MM        3.0

/* EKF */
#define EKF_Q_ROLL          0.001
#define EKF_Q_PITCH         0.001
#define EKF_Q_ROLL_BIAS     0.0001
#define EKF_Q_PITCH_BIAS    0.0001
#define EKF_R_ACCEL         0.05

/* ハードウェア設定 */
#define I2C_DEV             "/dev/i2c-1"
#define BNO055_ADDR         0x28
#define MODBUS_DEV          "/dev/ttyUSB0"
#define MODBUS_BAUD         38400

/* GPIO割り当て: {PP, DIR} */
#define GPIO_FL_PP          4
#define GPIO_FL_DIR         5
#define GPIO_FR_PP          17
#define GPIO_FR_DIR         6
#define GPIO_RL_PP          27
#define GPIO_RL_DIR         13
#define GPIO_RR_PP          22
#define GPIO_RR_DIR         19

/* ============================================================================
 * データ型
 * ============================================================================ */

typedef enum {
    AXIS_FL = 0,
    AXIS_FR = 1,
    AXIS_RL = 2,
    AXIS_RR = 3
} AxisID;

/* PID制御器 */
typedef struct {
    double kp, ki, kd;
    double integral;
    double prev_error;
    double max_integral;
    double dead_band;
} PID;

/* EKF状態 */
typedef struct {
    double roll;        /* rad */
    double pitch;       /* rad */
    double roll_bias;   /* rad/s */
    double pitch_bias;  /* rad/s */
    double P[4][4];
    double Q[4];
    double R;
    double dt;
    bool initialized;
} EKF;

/* 軸状態 */
typedef struct {
    int32_t position;       /* RS485読出し位置（エンコーダウント） */
    int32_t cmd_accum;      /* 指令パルス累積 */
    int32_t pulse_out;      /* 今回出力パルス数 */
    double bias;            /* ストローク均等化バイアス */
    bool dir;               /* true=UP(+), false=DOWN(-) */
    double height_mm;
} AxisState;

/* システム全体 */
typedef struct {
    /* 制御 */
    PID pid_pitch;
    PID pid_roll;
    EKF ekf;
    AxisState axes[NUM_AXES];

    /* ハードウェアハンドル */
    int i2c_fd;
    void *modbus_ctx;       /* modbus_t* */

    /* 状態 */
    double imu_roll_deg;
    double imu_pitch_deg;
    double ekf_roll_deg;
    double ekf_pitch_deg;
    double table_pitch_deg;
    double table_roll_deg;

    /* 統計 */
    int cycle_count;
    int bias_count;
    bool running;
} LECPA_System;

/* ============================================================================
 * API
 * ============================================================================ */

/* システム初期化・終了 */
int  lecpa_init(LECPA_System *sys);
void lecpa_shutdown(LECPA_System *sys);

/* 1制御周期の実行 */
void lecpa_control_cycle(LECPA_System *sys);

/* 状態取得 */
void lecpa_get_tilt(const LECPA_System *sys, double *pitch_deg, double *roll_deg);
void lecpa_get_positions(const LECPA_System *sys, double heights_mm[NUM_AXES]);

/* ログ出力 */
void lecpa_print_status(const LECPA_System *sys);

#endif
