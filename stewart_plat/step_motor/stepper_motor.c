/**
 * @file stepper_motor.c
 * @brief 双極ステッピングモータ駆動モデル実装
 */

#include "stepper_motor.h"
#include <stdio.h>
#include <math.h>

/* ============================================================================
 * フルステップ通電パターン（双極2相、1-2相励磁）
 * 
 * インデックス:  A相    B相
 *   0:           +      +
 *   1:           -      +
 *   2:           -      -
 *   3:           +      -
 * 
 * これはA4988/DRV8825のフルステップ通電シーケンスと等価。
 * ============================================================================ */
static const CoilState fullstep_pattern[FULLSTEP_PATTERN_LEN][NUM_COILS] = {
    { COIL_POS, COIL_POS },   /* 0: A+B+ */
    { COIL_NEG, COIL_POS },   /* 1: A-B+ */
    { COIL_NEG, COIL_NEG },   /* 2: A-B- */
    { COIL_POS, COIL_NEG },   /* 3: A+B- */
};

/* ハーフステップ通電パターン（8ステップ） */
static const CoilState halfstep_pattern[HALFSTEP_PATTERN_LEN][NUM_COILS] = {
    { COIL_POS, COIL_OFF },   /* 0: A+ */
    { COIL_POS, COIL_POS },   /* 1: A+B+ */
    { COIL_OFF, COIL_POS },   /* 2: B+ */
    { COIL_NEG, COIL_POS },   /* 3: A-B+ */
    { COIL_NEG, COIL_OFF },   /* 4: A- */
    { COIL_NEG, COIL_NEG },   /* 5: A-B- */
    { COIL_OFF, COIL_NEG },   /* 6: B- */
    { COIL_POS, COIL_NEG },   /* 7: A+B- */
};

/* マイクロステップ電流テーブル（sin/cos、256段階正規化） */
static const int microstep_current[65] = {
    0,   25,   50,   75,  100,  125,  150,  175,
  200,  225,  250,  275,  300,  325,  350,  375,
  400,  425,  450,  475,  500,  525,  550,  575,
  600,  625,  650,  675,  700,  725,  750,  775,
  800,  825,  850,  875,  900,  925,  950,  975,
 1000, 1024, 1049, 1074, 1099, 1124, 1149, 1174,
 1199, 1224, 1249, 1274, 1299, 1324, 1349, 1374,
 1399, 1424, 1449, 1474, 1499, 1524, 1549, 1574,
 1600
};

/* ============================================================================
 * 初期化
 * ============================================================================ */

void stepper_init(StepperMotor *motor, StepperMode mode) {
    motor->position = 0;
    motor->target_position = 0;
    motor->angle_deg = 0.0;
    motor->speed_rpm = 0.0;
    motor->coil_a = COIL_OFF;
    motor->coil_b = COIL_OFF;
    motor->coil_current_a = 0;
    motor->coil_current_b = 0;
    motor->step_index = 0;
    motor->mode = mode;
    motor->step_divisor = (int)mode;
    motor->vref = 1.0;
    motor->rsense = 0.1;
    motor->current_limit = 1.0;
    motor->enabled = true;
    motor->last_step_time = 0.0;
}

void stepper_set_current_limit(StepperMotor *motor, double vref, double rsense) {
    motor->vref = vref;
    motor->rsense = rsense;
    /* A4988: I_limit = VREF / (8 * RSENSE) */
    /* DRV8825: I_limit = VREF / (5 * RSENSE) */
    motor->current_limit = vref / (8.0 * rsense);
}

void stepper_set_target_position(StepperMotor *motor, int32_t target) {
    motor->target_position = target;
}

/* ============================================================================
 * パルスイベント処理
 * ============================================================================ */

/**
 * @brief パルスイベントを受けてモータを1ステップ駆動する
 * 
 * @param motor  ステッピングモータ構造体
 * @param event  パルス検出イベント（+1: CW, -1: CCW）
 */
void stepper_process_pulse(StepperMotor *motor, const PulseEvent *event) {
    if (!motor->enabled || event == NULL) {
        return;
    }

    if (event->direction > 0) {
        stepper_step_cw(motor);
    } else if (event->direction < 0) {
        stepper_step_ccw(motor);
    }
}

/* ============================================================================
 * ステップ実行
 * ============================================================================ */

void stepper_step_cw(StepperMotor *motor) {
    int pattern_len = (motor->mode == STEPPER_MODE_FULLSTEP) 
                        ? FULLSTEP_PATTERN_LEN : HALFSTEP_PATTERN_LEN;

    /* インデックスを進める（CW = インデックス増加） */
    motor->step_index = (motor->step_index + 1) % pattern_len;
    motor->position += 1;

    stepper_update_coils(motor);
}

void stepper_step_ccw(StepperMotor *motor) {
    int pattern_len = (motor->mode == STEPPER_MODE_FULLSTEP) 
                        ? FULLSTEP_PATTERN_LEN : HALFSTEP_PATTERN_LEN;

    /* インデックスを戻す（CCW = インデックス減少） */
    motor->step_index = (motor->step_index - 1 + pattern_len) % pattern_len;
    motor->position -= 1;

    stepper_update_coils(motor);
}

/* ============================================================================
 * 通電パーン更新
 * ============================================================================ */

/**
 * @brief 現在のstep_indexに基づきコイル通電状態を更新する
 * 
 * フルステップ: 4パターン循環
 * ハーフステップ: 8パターン循環
 * マイクロステップ: sin/cos電流テーブルを参照
 */
void stepper_update_coils(StepperMotor *motor) {
    if (motor->mode == STEPPER_MODE_FULLSTEP) {
        motor->coil_a = fullstep_pattern[motor->step_index][0];
        motor->coil_b = fullstep_pattern[motor->step_index][1];

        /* 電流を最大値に設定（フルステップはON/OFF制御） */
        motor->coil_current_a = (motor->coil_a == COIL_POS) ? 255 
                              : (motor->coil_a == COIL_NEG) ? -255 : 0;
        motor->coil_current_b = (motor->coil_b == COIL_POS) ? 255 
                              : (motor->coil_b == COIL_NEG) ? -255 : 0;

    } else if (motor->mode == STEPPER_MODE_HALFSTEP) {
        motor->coil_a = halfstep_pattern[motor->step_index][0];
        motor->coil_b = halfstep_pattern[motor->step_index][1];

        motor->coil_current_a = (motor->coil_a == COIL_POS) ? 255 
                              : (motor->coil_a == COIL_NEG) ? -255 : 0;
        motor->coil_current_b = (motor->coil_b == COIL_POS) ? 255 
                              : (motor->coil_b == COIL_NEG) ? -255 : 0;

    } else {
        /* マイクロステップ: sin/cos電流テーブルを使用 */
        int microsteps = (int)motor->mode;
        int index = motor->step_index % microsteps;
        int quadrant = motor->step_index / microsteps;

        /* sin/cosテーブルから電流値を取得（0~1600を0~255にスケーリング） */
        int sin_val = microstep_current[index] * 255 / 1600;
        int cos_val = microstep_current[microsteps - index] * 255 / 1600;

        switch (quadrant % 4) {
            case 0: motor->coil_current_a =  sin_val; motor->coil_current_b =  cos_val; break;
            case 1: motor->coil_current_a =  cos_val; motor->coil_current_b = -sin_val; break;
            case 2: motor->coil_current_a = -sin_val; motor->coil_current_b = -cos_val; break;
            case 3: motor->coil_current_a = -cos_val; motor->coil_current_b =  sin_val; break;
        }

        motor->coil_a = (motor->coil_current_a > 0) ? COIL_POS 
                      : (motor->coil_current_a < 0) ? COIL_NEG : COIL_OFF;
        motor->coil_b = (motor->coil_current_b > 0) ? COIL_POS 
                      : (motor->coil_current_b < 0) ? COIL_NEG : COIL_OFF;
    }

    /* 角度更新 */
    double step_angle = 360.0 / (STEPS_PER_REV * motor->step_divisor);
    motor->angle_deg = (motor->position % (STEPS_PER_REV * motor->step_divisor)) * step_angle;
    if (motor->angle_deg < 0) motor->angle_deg += 360.0;
}

/* ============================================================================
 * 電流チョッピング（簡易モデル）
 * ============================================================================ */

/**
 * @brief 電流チョッピングの簡易シミュレーション
 * 
 * A4988/DRV8825のPWM電流制御をモデル化。
 * 目標電流値を超えたらコイル電流を制限する。
 * 
 * @param motor ステッピングモータ構造体
 */
void stepper_chop_current(StepperMotor *motor) {
    /* 電流制限値を255スケールに換算 */
    int limit_scaled = (int)(motor->current_limit / (motor->vref / (8.0 * motor->rsense)) * 255);
    if (limit_scaled > 255) limit_scaled = 255;
    if (limit_scaled < 0) limit_scaled = 0;

    /* A相電流制限 */
    if (motor->coil_current_a > limit_scaled) {
        motor->coil_current_a = limit_scaled;
    } else if (motor->coil_current_a < -limit_scaled) {
        motor->coil_current_a = -limit_scaled;
    }

    /* B相電流制限 */
    if (motor->coil_current_b > limit_scaled) {
        motor->coil_current_b = limit_scaled;
    } else if (motor->coil_current_b < -limit_scaled) {
        motor->coil_current_b = -limit_scaled;
    }
}

/* ============================================================================
 * 状態取得・表示
 * ============================================================================ */

double stepper_get_angle(const StepperMotor *motor) {
    return motor->angle_deg;
}

/**
 * @brief 回転速度を計算（rpm）
 * 
 * @param motor  ステッピングモータ構造体
 * @param dt     経過時間（s）
 * @return 回転速度（rpm）
 */
double stepper_get_speed_rpm(const StepperMotor *motor, double dt) {
    if (dt <= 0) return 0.0;
    double steps_per_sec = fabs((double)motor->position) / dt;
    double rev_per_sec = steps_per_sec / (STEPS_PER_REV * motor->step_divisor);
    return rev_per_sec * 60.0;
}

const char* stepper_coil_state_str(CoilState state) {
    switch (state) {
        case COIL_OFF: return "OFF";
        case COIL_POS: return "POS(+)";
        case COIL_NEG: return "NEG(-)";
        default:       return "???";
    }
}

void stepper_print_state(const StepperMotor *motor) {
    printf("  位置: %6ld step | 角度: %6.2f° | 速度: %6.2f rpm\n",
           (long)motor->position, motor->angle_deg, motor->speed_rpm);
    printf("  コイルA: %6s | 電流: %+4d | コイルB: %6s | 電流: %+4d\n",
           stepper_coil_state_str(motor->coil_a), motor->coil_current_a,
           stepper_coil_state_str(motor->coil_b), motor->coil_current_b);
    printf("  通電パターン[%d]: ", motor->step_index);
    if (motor->mode == STEPPER_MODE_FULLSTEP) {
        printf("A%s B%s\n",
               motor->coil_a == COIL_POS ? "+" : (motor->coil_a == COIL_NEG ? "-" : "0"),
               motor->coil_b == COIL_POS ? "+" : (motor->coil_b == COIL_NEG ? "-" : "0"));
    } else {
        printf("(microstep index=%d)\n", motor->step_index);
    }
}

void stepper_print_coil_table(void) {
    printf("\n【フルステップ通電パターン】\n");
    printf("  Idx |  A相  |  B相  | 角度(°)\n");
    printf("  ----|-------|-------|--------\n");
    for (int i = 0; i < FULLSTEP_PATTERN_LEN; i++) {
        double angle = i * (360.0 / FULLSTEP_PATTERN_LEN);
        const char *a_str = (fullstep_pattern[i][0] == COIL_POS) ? "+" : "-";
        const char *b_str = (fullstep_pattern[i][1] == COIL_POS) ? "+" : "-";
        printf("   %d  |  A%s   |  B%s   | %6.1f\n", i, a_str, b_str, angle);
    }

    printf("\n【ハーフステップ通電パターン】\n");
    printf("  Idx |  A相  |  B相  | 角度(°)\n");
    printf("  ----|-------|-------|--------\n");
    for (int i = 0; i < HALFSTEP_PATTERN_LEN; i++) {
        double angle = i * (360.0 / HALFSTEP_PATTERN_LEN);
        const char *a_str = (halfstep_pattern[i][0] == COIL_POS) ? "+" 
                          : (halfstep_pattern[i][0] == COIL_NEG) ? "-" : "0";
        const char *b_str = (halfstep_pattern[i][1] == COIL_POS) ? "+" 
                          : (halfstep_pattern[i][1] == COIL_NEG) ? "-" : "0";
        printf("   %d  |  A%s   |  B%s   | %6.1f\n", i, a_str, b_str, angle);
    }
}
