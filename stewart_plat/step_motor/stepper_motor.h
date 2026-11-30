/**
 * @file stepper_motor.h
 * @brief 双極ステッピングモータ駆動モデル
 * 
 * パルス検出器からのイベントを受けて、コイル通電パターンを更新し、
 * モータの回転・位置をシミュレートする。
 * A4988/DRV8825 互換のフルステップ/ハーフステップ対応。
 */

#ifndef STEPPER_MOTOR_H
#define STEPPER_MOTOR_H

#include <stdint.h>
#include <stdbool.h>
#include "pulse_detector.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * 定数定義
 * ============================================================================ */

/** 1回転あたりのフルステップ数（典型値: 1.8°/step → 200step/rev） */
#define STEPS_PER_REV       (200)

/** コイル数（双極2相） */
#define NUM_COILS           (2)

/** フルステップの通電パターン数（1-2相励磁の1周期=4ステップ） */
#define FULLSTEP_PATTERN_LEN (4)

/** ハーフステップの通電パターン数（8ステップ） */
#define HALFSTEP_PATTERN_LEN (8)

/** 電流チョッピング分解能 */
#define CURRENT_RESOLUTION  (256)

/* ============================================================================
 * データ型定義
 * ============================================================================ */

/** ステッピングモード */
typedef enum {
    STEPPER_MODE_FULLSTEP  = 1,  /**< フルステップ（1.8°/step） */
    STEPPER_MODE_HALFSTEP  = 2,  /**< ハーフステップ（0.9°/step） */
    STEPPER_MODE_QUARTER   = 4,  /**< 1/4ステップ */
    STEPPER_MODE_EIGHTH    = 8,  /**< 1/8ステップ */
    STEPPER_MODE_SIXTEENTH  = 16  /**< 1/16ステップ */
} StepperMode;

/** コイル通電状態 */
typedef enum {
    COIL_OFF    = 0,  /**< 通電なし */
    COIL_POS    = 1,  /**< 正方向通電（+電流） */
    COIL_NEG    = 2   /**< 負方向通電（-電流） */
} CoilState;

/** ステッピングモータ状態 */
typedef struct {
    /* 位置・速度 */
    int32_t position;           /**< 現在位置（ステップ数、符号付き） */
    int32_t target_position;    /**< 目標位置（ステップ数） */
    double angle_deg;           /**< 現在角度（度） */
    double speed_rpm;           /**< 回転速度（rpm） */

    /* 通電状態 */
    CoilState coil_a;           /**< A相コイル通電状態 */
    CoilState coil_b;           /**< B相コイル通電状態 */
    int coil_current_a;        /**< A相電流（-255 ~ +255、チョッピング分解能） */
    int coil_current_b;        /**< B相電流（-255 ~ +255） */

    /* ステップ制御 */
    int step_index;             /**< 通電パターンインデックス */
    StepperMode mode;           /**< マイクロステップモード */
    int step_divisor;           /**< 分周比（1,2,4,8,16） */

    /* 電流制限 */
    double vref;                /**< 電流設定電圧（V） */
    double rsense;              /**< 検出抵抗（Ω） */
    double current_limit;       /**< 電流制限値（A） */

    /* 駆動状態 */
    bool enabled;               /**< イネーブル状態 */
    double last_step_time;      /**< 前回ステップ時刻（s） */
} StepperMotor;

/* ============================================================================
 * 関数プロトタイプ
 * ============================================================================ */

/* 初期化 */
void stepper_init(StepperMotor *motor, StepperMode mode);
void stepper_set_current_limit(StepperMotor *motor, double vref, double rsense);
void stepper_set_target_position(StepperMotor *motor, int32_t target);

/* パルスイベント処理 */
void stepper_process_pulse(StepperMotor *motor, const PulseEvent *event);

/* ステップ実行 */
void stepper_step_cw(StepperMotor *motor);   /**< 時計回り1ステップ */
void stepper_step_ccw(StepperMotor *motor);  /**< 反時計回り1ステップ */

/* 通電パターン更新 */
void stepper_update_coils(StepperMotor *motor);

/* 電流チョッピング（簡易モデル） */
void stepper_chop_current(StepperMotor *motor);

/* 状態取得 */
double stepper_get_angle(const StepperMotor *motor);
double stepper_get_speed_rpm(const StepperMotor *motor, double dt);
const char* stepper_coil_state_str(CoilState state);

/* 表示 */
void stepper_print_state(const StepperMotor *motor);
void stepper_print_coil_table(void);

#ifdef __cplusplus
}
#endif

#endif /* STEPPER_MOTOR_H */
