/**
 * @file pulse_stepper_integrated.c
 * @brief パルス検出 → ステッピングモータ駆動 統合シミュレータ（単一ファイル版）
 * 
 * 差動レシーバ(AM26LS32相当) → シュミットトリガ → エッジ検出 → パルス形態解釈
 * → ステッピングモータ通電パターン更新 → 電流チョッピング → 位置・角度・速度更新
 * 
 * コンパイル:
 *   gcc -o pulse_stepper_integrated pulse_stepper_integrated.c -lm
 * 実行:
 *   ./pulse_stepper_integrated
 */

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <math.h>

/* ============================================================================
 * 定数定義
 * ============================================================================ */

/* --- 差動レシーバ（AM26LS32相当） --- */
#define DIFF_VTH_P          (0.2)   /* 正閾値 (V) */
#define DIFF_VTH_N          (-0.2)  /* 負閾値 (V) */
#define DIFF_VICM_MAX       (7.0)   /* 同相入力範囲 (V) */

/* --- シュミットトリガ --- */
#define SCHMITT_VT_PLUS     (1.7)   /* 立ち上がり閾値 (V) */
#define SCHMITT_VT_MINUS    (1.3)   /* 立ち下がり閾値 (V) */

/* --- 差動ドライバ（AM26LS31相当） --- */
#define DRIVER_VOH          (3.3)   /* High出力 (V) */
#define DRIVER_VOL          (0.0)   /* Low出力 (V) */

/* --- バッファサイズ --- */
#define HISTORY_MAX         (4096)
#define EVENTS_MAX          (1024)

/* --- ステッピングモータ --- */
#define STEPS_PER_REV       (200)   /* 1.8°/step → 200step/rev */
#define NUM_COILS           (2)     /* 双極2相 */
#define FULLSTEP_PATTERN_LEN (4)
#define HALFSTEP_PATTERN_LEN (8)
#define CURRENT_RESOLUTION   (256)

/* --- シミュレーションパラメータ --- */
#define PULSE_FREQ_HZ       (1000000.0)   /* 1MHz */
#define SIM_DURATION_S      (1.0e-3)       /* 1ms */
#define SAMPLE_RATE_HZ      (100000000.0) /* 100MHzサンプリング */
#define MAX_SAMPLES         (102400)

/* ============================================================================
 * データ型定義（パルス検出器）
 * ============================================================================ */

/** パルス入力形態（SMC PA13設定に対応） */
typedef enum {
    PULSE_MODE_CW_CCW    = 0,  /* 2パルス方式: 正転パルス(PP) / 逆転パルス(NP) */
    PULSE_MODE_PULSE_DIR = 1,  /* 1パルス方式: パルス列(CLK) / 方向(DIR) */
    PULSE_MODE_AB_PHASE  = 2   /* A相/B相方式: クワドラチャーエンコーダ */
} PulseMode;

/** エッジ種別 */
typedef enum {
    EDGE_NONE    = 0,
    EDGE_RISING  = 1,
    EDGE_FALLING = 2
} EdgeType;

/** 差動信号の1サンプル */
typedef struct {
    double t;    /* 時刻 (s) */
    double vp;   /* +端子電圧 (V) */
    double vm;   /* -端子電圧 (V) */
} DifferentialSample;

/** パルスイベント */
typedef struct {
    double t;          /* 発生時刻 (s) */
    const char *axis;  /* "PP", "NP", "CLK", "A" など */
    int direction;     /* +1: 正転/CW, -1: 逆転/CCW */
} PulseEvent;

/** パルスイベント履歴 */
typedef struct {
    PulseEvent events[EVENTS_MAX];
    size_t count;
} EventHistory;

/** 差動レシーバ履歴 */
typedef struct {
    double t[HISTORY_MAX];
    double vod[HISTORY_MAX];
    double vicm[HISTORY_MAX];
    size_t count;
} DiffHistory;

/** シュミットトリガ履歴 */
typedef struct {
    double t[HISTORY_MAX];
    bool state[HISTORY_MAX];
    size_t count;
} SchmittHistory;

/** エッジ検出履歴 */
typedef struct {
    double t[EVENTS_MAX];
    EdgeType edge[EVENTS_MAX];
    size_t count;
} EdgeHistory;

/** 差動レシーバ（AM26LS32当） */
typedef struct {
    double vth_p;
    double vth_n;
    double vicm_max;
    DiffHistory history;
} DifferentialReceiver;

/** シュミットトリガ入力バッファ */
typedef struct {
    double v_t_plus;
    double v_t_minus;
    bool state;
    SchmittHistory history;
} SchmittTrigger;

/** エッジ検出回路 */
typedef struct {
    bool prev_state;
    EdgeHistory history;
} EdgeDetector;

/** パルス形態解釈回路 */
typedef struct {
    PulseMode mode;
    bool pp_prev;
    bool np_prev;
    bool dir_state;
    EventHistory history;
} PulseInterpreter;

/** パルス検出器全体（4段構成） */
typedef struct {
    DifferentialReceiver diff_pp;
    DifferentialReceiver diff_np;
    SchmittTrigger schmitt_pp;
    SchmittTrigger schmitt_np;
    EdgeDetector edge_pp;
    EdgeDetector edge_np;
    PulseInterpreter interpreter;
} PulseDetector;

/* ============================================================================
 * データ型定義（ステッピングモータ）
 * ============================================================================ */

/** ステッピングモード */
typedef enum {
    STEPPER_MODE_FULLSTEP  = 1,
    STEPPER_MODE_HALFSTEP  = 2,
    STEPPER_MODE_QUARTER   = 4,
    STEPPER_MODE_EIGHTH    = 8,
    STEPPER_MODE_SIXTEENTH = 16
} StepperMode;

/** コイル通電状態 */
typedef enum {
    COIL_OFF = 0,
    COIL_POS = 1,
    COIL_NEG = 2
} CoilState;

/** ステッピングモータ状態 */
typedef struct {
    int32_t position;
    int32_t target_position;
    double angle_deg;
    double speed_rpm;
    CoilState coil_a;
    CoilState coil_b;
    int coil_current_a;
    int coil_current_b;
    int step_index;
    StepperMode mode;
    int step_divisor;
    double vref;
    double rsense;
    double current_limit;
    bool enabled;
    double last_step_time;
} StepperMotor;

/* ============================================================================
 * 乱数生成（簡易 xorshift）
 * ============================================================================ */
static uint32_t xorshift_seed = 1;

static void xorshift_srand(unsigned int seed) {
    xorshift_seed = (seed == 0) ? 1 : seed;
}

static uint32_t xorshift_rand(void) {
    xorshift_seed ^= xorshift_seed << 13;
    xorshift_seed ^= xorshift_seed >> 17;
    xorshift_seed ^= xorshift_seed << 5;
    return xorshift_seed;
}

static double random_uniform(double min, double max) {
    return min + (max - min) * ((double)xorshift_rand() / 4294967295.0);
}

/* ============================================================================
 * 差動レシーバ（AM26LS32相当）
 * ============================================================================ */

static void diff_receiver_init(DifferentialReceiver *rx, double vth_p, double vth_n, double vicm_max) {
    rx->vth_p = vth_p;
    rx->vth_n = vth_n;
    rx->vicm_max = vicm_max;
    rx->history.count = 0;
}

static bool diff_receiver_process(DifferentialReceiver *rx, const DifferentialSample *sample) {
    double vod = sample->vp - sample->vm;
    double vicm = (sample->vp + sample->vm) / 2.0;

    size_t idx = rx->history.count;
    if (idx < HISTORY_MAX) {
        rx->history.t[idx] = sample->t;
        rx->history.vod[idx] = vod;
        rx->history.vicm[idx] = vicm;
        rx->history.count++;
    }

    if (fabs(vicm) > rx->vicm_max) {
        return false;
    }

    if (vod > rx->vth_p) {
        return true;
    } else if (vod < rx->vth_n) {
        return false;
    } else {
        return (vod >= 0.0);
    }
}

/* ============================================================================
 * シュミットトリガ
 * ============================================================================ */

static void schmitt_init(SchmittTrigger *st, double v_t_plus, double v_t_minus) {
    st->v_t_plus = v_t_plus;
    st->v_t_minus = v_t_minus;
    st->state = false;
    st->history.count = 0;
}

static bool schmitt_process(SchmittTrigger *st, double t, bool voltage) {
    double v = voltage ? DRIVER_VOH : DRIVER_VOL;

    if (v > st->v_t_plus && !st->state) {
        st->state = true;
    } else if (v < st->v_t_minus && st->state) {
        st->state = false;
    }

    size_t idx = st->history.count;
    if (idx < HISTORY_MAX) {
        st->history.t[idx] = t;
        st->history.state[idx] = st->state;
        st->history.count++;
    }

    return st->state;
}

/* ============================================================================
 * エッジ検出回路
 * ============================================================================ */

static void edge_detector_init(EdgeDetector *ed) {
    ed->prev_state = false;
    ed->history.count = 0;
}

static EdgeType edge_detector_process(EdgeDetector *ed, double t, bool state) {
    EdgeType edge = EDGE_NONE;

    if (state && !ed->prev_state) {
        edge = EDGE_RISING;
    } else if (!state && ed->prev_state) {
        edge = EDGE_FALLING;
    }

    if (edge != EDGE_NONE) {
        size_t idx = ed->history.count;
        if (idx < EVENTS_MAX) {
            ed->history.t[idx] = t;
            ed->history.edge[idx] = edge;
            ed->history.count++;
        }
    }

    ed->prev_state = state;
    return edge;
}

/* ============================================================================
 * パルス形態解釈回路
 * ============================================================================ */

static void pulse_interpreter_init(PulseInterpreter *pi, PulseMode mode) {
    pi->mode = mode;
    pi->pp_prev = false;
    pi->np_prev = false;
    pi->dir_state = false;
    pi->history.count = 0;
}

static void pulse_interpreter_process(PulseInterpreter *pi, double t, bool pp_state, bool np_state) {
    switch (pi->mode) {
        case PULSE_MODE_CW_CCW:
            if (pp_state && !pi->pp_prev) {
                size_t idx = pi->history.count;
                if (idx < EVENTS_MAX) {
                    pi->history.events[idx].t = t;
                    pi->history.events[idx].axis = "PP";
                    pi->history.events[idx].direction = +1;
                    pi->history.count++;
                }
            }
            if (np_state && !pi->np_prev) {
                size_t idx = pi->history.count;
                if (idx < EVENTS_MAX) {
                    pi->history.events[idx].t = t;
                    pi->history.events[idx].axis = "NP";
                    pi->history.events[idx].direction = -1;
                    pi->history.count++;
                }
            }
            break;

        case PULSE_MODE_PULSE_DIR:
            if (pp_state && !pi->pp_prev) {
                int direction = np_state ? +1 : -1;
                size_t idx = pi->history.count;
                if (idx < EVENTS_MAX) {
                    pi->history.events[idx].t = t;
                    pi->history.events[idx].axis = "CLK";
                    pi->history.events[idx].direction = direction;
                    pi->history.count++;
                }
            }
            pi->dir_state = np_state;
            break;

        case PULSE_MODE_AB_PHASE:
            if (pp_state && !pi->pp_prev) {
                int direction = !np_state ? +1 : -1;
                size_t idx = pi->history.count;
                if (idx < EVENTS_MAX) {
                    pi->history.events[idx].t = t;
                    pi->history.events[idx].axis = "A";
                    pi->history.events[idx].direction = direction;
                    pi->history.count++;
                }
            }
            break;
    }

    pi->pp_prev = pp_state;
    pi->np_prev = np_state;
}

/* ============================================================================
 * パルス検出器全体
 * ============================================================================ */

static void pulse_detector_init(PulseDetector *pd, PulseMode mode) {
    diff_receiver_init(&pd->diff_pp, DIFF_VTH_P, DIFF_VTH_N, DIFF_VICM_MAX);
    diff_receiver_init(&pd->diff_np, DIFF_VTH_P, DIFF_VTH_N, DIFF_VICM_MAX);
    schmitt_init(&pd->schmitt_pp, SCHMITT_VT_PLUS, SCHMITT_VT_MINUS);
    schmitt_init(&pd->schmitt_np, SCHMITT_VT_PLUS, SCHMITT_VT_MINUS);
    edge_detector_init(&pd->edge_pp);
    edge_detector_init(&pd->edge_np);
    pulse_interpreter_init(&pd->interpreter, mode);
}

static void pulse_detector_feed(PulseDetector *pd, const DifferentialSample *pp, const DifferentialSample *np) {
    bool raw_pp = diff_receiver_process(&pd->diff_pp, pp);
    bool raw_np = diff_receiver_process(&pd->diff_np, np);

    bool st_pp = schmitt_process(&pd->schmitt_pp, pp->t, raw_pp);
    bool st_np = schmitt_process(&pd->schmitt_np, np->t, raw_np);

    edge_detector_process(&pd->edge_pp, pp->t, st_pp);
    edge_detector_process(&pd->edge_np, np->t, st_np);

    pulse_interpreter_process(&pd->interpreter, pp->t, st_pp, st_np);
}

/* ============================================================================
 * 波形生成
 * ============================================================================ */

static int generate_differential_pulse(
    DifferentialSample *out, int max_samples,
    double freq, double duration, double rise_fall_time,
    double noise_amp, double common_noise_amp, double sample_rate, unsigned int seed
) {
    xorshift_srand(seed);

    double dt = 1.0 / sample_rate;
    double period = 1.0 / freq;
    double tr_norm = rise_fall_time / period;
    int count = (int)(duration * sample_rate);
    if (count > max_samples) count = max_samples;

    for (int i = 0; i < count; i++) {
        double t = i * dt;
        double phase = fmod(t, period) / period;
        double ideal;

        if (phase < 0.5 - tr_norm / 2.0) {
            ideal = 1.0;
        } else if (phase < 0.5 + tr_norm / 2.0) {
            ideal = 1.0 - (phase - (0.5 - tr_norm / 2.0)) / tr_norm;
        } else if (phase < 1.0 - tr_norm / 2.0) {
            ideal = 0.0;
        } else {
            ideal = (phase - (1.0 - tr_norm / 2.0)) / tr_norm;
        }

        double vp_ideal = DRIVER_VOH * ideal;
        double vm_ideal = DRIVER_VOH * (1.0 - ideal);

        double diff_noise = random_uniform(-noise_amp, noise_amp);
        double common_noise = random_uniform(-common_noise_amp, common_noise_amp);

        out[i].t = t;
        out[i].vp = vp_ideal + common_noise + diff_noise / 2.0;
        out[i].vm = vm_ideal + common_noise - diff_noise / 2.0;
    }

    return count;
}

static void shift_waveform(DifferentialSample *dst, const DifferentialSample *src, int count, double shift_ratio) {
    int shift = (int)(count * shift_ratio) % count;

    for (int i = 0; i < count; i++) {
        int src_idx = (i + shift) % count;
        dst[i].t = src[i].t;
        dst[i].vp = src[src_idx].vp;
        dst[i].vm = src[src_idx].vm;
    }
}

/* ============================================================================
 * ステッピングモータ通電パターン
 * ============================================================================ */

static const CoilState fullstep_pattern[FULLSTEP_PATTERN_LEN][NUM_COILS] = {
    { COIL_POS, COIL_POS },
    { COIL_NEG, COIL_POS },
    { COIL_NEG, COIL_NEG },
    { COIL_POS, COIL_NEG },
};

static const CoilState halfstep_pattern[HALFSTEP_PATTERN_LEN][NUM_COILS] = {
    { COIL_POS, COIL_OFF },
    { COIL_POS, COIL_POS },
    { COIL_OFF, COIL_POS },
    { COIL_NEG, COIL_POS },
    { COIL_NEG, COIL_OFF },
    { COIL_NEG, COIL_NEG },
    { COIL_OFF, COIL_NEG },
    { COIL_POS, COIL_NEG },
};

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
 * ステッピングモータ初期化
 * ============================================================================ */

static void stepper_init(StepperMotor *motor, StepperMode mode) {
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

static void stepper_set_current_limit(StepperMotor *motor, double vref, double rsense) {
    motor->vref = vref;
    motor->rsense = rsense;
    motor->current_limit = vref / (8.0 * rsense);
}

/* ============================================================================
 * ステッピングモータ駆動
 * ============================================================================ */

static void stepper_update_coils(StepperMotor *motor) {
    if (motor->mode == STEPPER_MODE_FULLSTEP) {
        motor->coil_a = fullstep_pattern[motor->step_index][0];
        motor->coil_b = fullstep_pattern[motor->step_index][1];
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
        int microsteps = (int)motor->mode;
        int index = motor->step_index % microsteps;
        int quadrant = motor->step_index / microsteps;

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

    double step_angle = 360.0 / (STEPS_PER_REV * motor->step_divisor);
    motor->angle_deg = (motor->position % (STEPS_PER_REV * motor->step_divisor)) * step_angle;
    if (motor->angle_deg < 0) motor->angle_deg += 360.0;
}

static void stepper_step_cw(StepperMotor *motor) {
    int pattern_len = (motor->mode == STEPPER_MODE_FULLSTEP) 
                        ? FULLSTEP_PATTERN_LEN : HALFSTEP_PATTERN_LEN;
    motor->step_index = (motor->step_index + 1) % pattern_len;
    motor->position += 1;
    stepper_update_coils(motor);
}

static void stepper_step_ccw(StepperMotor *motor) {
    int pattern_len = (motor->mode == STEPPER_MODE_FULLSTEP) 
                        ? FULLSTEP_PATTERN_LEN : HALFSTEP_PATTERN_LEN;
    motor->step_index = (motor->step_index - 1 + pattern_len) % pattern_len;
    motor->position -= 1;
    stepper_update_coils(motor);
}

static void stepper_process_pulse(StepperMotor *motor, const PulseEvent *event) {
    if (!motor->enabled || event == NULL) return;

    if (event->direction > 0) {
        stepper_step_cw(motor);
    } else if (event->direction < 0) {
        stepper_step_ccw(motor);
    }
}

/* ============================================================================
 * 電流チョッピング
 * ============================================================================ */

static void stepper_chop_current(StepperMotor *motor) {
    int limit_scaled = (int)(motor->current_limit / (motor->vref / (8.0 * motor->rsense)) * 255);
    if (limit_scaled > 255) limit_scaled = 255;
    if (limit_scaled < 0) limit_scaled = 0;

    if (motor->coil_current_a > limit_scaled) {
        motor->coil_current_a = limit_scaled;
    } else if (motor->coil_current_a < -limit_scaled) {
        motor->coil_current_a = -limit_scaled;
    }

    if (motor->coil_current_b > limit_scaled) {
        motor->coil_current_b = limit_scaled;
    } else if (motor->coil_current_b < -limit_scaled) {
        motor->coil_current_b = -limit_scaled;
    }
}

/* ============================================================================
 * ステッピングモータ状態取得・表示
 * ============================================================================ */

static double stepper_get_speed_rpm(const StepperMotor *motor, double dt) {
    if (dt <= 0) return 0.0;
    double steps_per_sec = fabs((double)motor->position) / dt;
    double rev_per_sec = steps_per_sec / (STEPS_PER_REV * motor->step_divisor);
    return rev_per_sec * 60.0;
}

static const char* coil_state_str(CoilState state) {
    switch (state) {
        case COIL_OFF: return "OFF";
        case COIL_POS: return "POS(+)";
        case COIL_NEG: return "NEG(-)";
        default:       return "???";
    }
}

static void stepper_print_state(const StepperMotor *motor) {
    printf("  位置: %6ld step | 角度: %6.2f deg | 速度: %6.2f rpm\n",
           (long)motor->position, motor->angle_deg, motor->speed_rpm);
    printf("  コイルA: %6s | 電流: %+4d | コイルB: %6s | 電流: %+4d\n",
           coil_state_str(motor->coil_a), motor->coil_current_a,
           coil_state_str(motor->coil_b), motor->coil_current_b);
    printf("  通電パターン[%d]: ", motor->step_index);
    if (motor->mode == STEPPER_MODE_FULLSTEP) {
        printf("A%s B%s\n",
               motor->coil_a == COIL_POS ? "+" : (motor->coil_a == COIL_NEG ? "-" : "0"),
               motor->coil_b == COIL_POS ? "+" : (motor->coil_b == COIL_NEG ? "-" : "0"));
    } else {
        printf("(microstep index=%d)\n", motor->step_index);
    }
}

static void stepper_print_coil_table(void) {
    printf("\n【フルステップ通電パターン】\n");
    printf("  Idx |  A相  |  B相  | 角度(deg)\n");
    printf("  ----|-------|-------|----------\n");
    for (int i = 0; i < FULLSTEP_PATTERN_LEN; i++) {
        double angle = i * (360.0 / FULLSTEP_PATTERN_LEN);
        const char *a_str = (fullstep_pattern[i][0] == COIL_POS) ? "+" : "-";
        const char *b_str = (fullstep_pattern[i][1] == COIL_POS) ? "+" : "-";
        printf("   %d  |  A%s   |  B%s   | %8.1f\n", i, a_str, b_str, angle);
    }

    printf("\n【ハーフステップ通電パターン】\n");
    printf("  Idx |  A相  |  B相  | 角度(deg)\n");
    printf("  ----|-------|-------|----------\n");
    for (int i = 0; i < HALFSTEP_PATTERN_LEN; i++) {
        double angle = i * (360.0 / HALFSTEP_PATTERN_LEN);
        const char *a_str = (halfstep_pattern[i][0] == COIL_POS) ? "+" 
                          : (halfstep_pattern[i][0] == COIL_NEG) ? "-" : "0";
        const char *b_str = (halfstep_pattern[i][1] == COIL_POS) ? "+" 
                          : (halfstep_pattern[i][1] == COIL_NEG) ? "-" : "0";
        printf("   %d  |  A%s   |  B%s   | %8.1f\n", i, a_str, b_str, angle);
    }
}

/* ============================================================================
 * パルス検出結果表示
 * ============================================================================ */

static void print_pulse_summary(const PulseDetector *pd) {
    printf("\n【① 差動レシーバ（AM26LS32相当）】\n");
    printf("  正閾値: +%.1fV / 負閾値: %.1fV\n", pd->diff_pp.vth_p, pd->diff_pp.vth_n);
    printf("  同相範囲: +/-%.1fV\n", pd->diff_pp.vicm_max);
    printf("  PP子 差動電圧履歴（最初の10点）:\n");
    for (size_t i = 0; i < 10 && i < pd->diff_pp.history.count; i++) {
        double t = pd->diff_pp.history.t[i];
        double vod = pd->diff_pp.history.vod[i];
        double vicm = pd->diff_pp.history.vicm[i];
        const char *status = (vod > 0.2) ? "High" : ((vod < -0.2) ? "Low" : "?");
        printf("    t=%7.1fns | VOD=%+7.3fV | VICM=%+7.3fV | %s\n", t * 1e9, vod, vicm, status);
    }

    printf("\n【② シュミットトリガ】\n");
    printf("  立ち上がり閾値: %.1fV\n", pd->schmitt_pp.v_t_plus);
    printf("  立ち下がり閾値: %.1fV\n", pd->schmitt_pp.v_t_minus);
    printf("  ヒステリシス幅: %.1fV\n", pd->schmitt_pp.v_t_plus - pd->schmitt_pp.v_t_minus);
    printf("  PP端子 出力履歴（最初の10点）:\n");
    for (size_t i = 0; i < 10 && i < pd->schmitt_pp.history.count; i++) {
        printf("    t=%7.1fns | STATE=%s\n", pd->schmitt_pp.history.t[i] * 1e9,
               pd->schmitt_pp.history.state[i] ? "High" : "Low");
    }

    printf("\n【③ エッジ検出回路】\n");
    printf("  PP端子 検出エッジ数: %zu\n", pd->edge_pp.history.count);
    printf("  NP端子 検出エッジ数: %zu\n", pd->edge_np.history.count);
    printf("  PP端子 立ち上がりエッジ（最初の5点）:\n");
    int printed = 0;
    for (size_t i = 0; i < pd->edge_pp.history.count && printed < 5; i++) {
        if (pd->edge_pp.history.edge[i] == EDGE_RISING) {
            printf("    t=%.2f us | RISING\n", pd->edge_pp.history.t[i] * 1e6);
            printed++;
        }
    }

    printf("\n【④ パルス形態解釈（PA13=0: 2パルス方式）】\n");
    printf("  検出イベント数: %zu\n", pd->interpreter.history.count);
    printf("  イベント一覧（最初の10件）:\n");
    for (size_t i = 0; i < 10 && i < pd->interpreter.history.count; i++) {
        const PulseEvent *ev = &pd->interpreter.history.events[i];
        const char *dir_str = (ev->direction > 0) ? "正転(CW)" : "逆転(CCW)";
        printf("    t=%6.2f us | %s | %s\n", ev->t * 1e6, ev->axis, dir_str);
    }
}

/* ============================================================================
 * メイン関数
 * ============================================================================ */

int main(void) {
    printf("======================================================================\n");
    printf("パルス検出 → ステッピングモータ駆動 統合シミュレータ\n");
    printf("======================================================================\n");

    /* === シミュレーションパラメータ === */
    double freq = PULSE_FREQ_HZ;
    double duration = SIM_DURATION_S;
    double rise_time = 20e-9;
    double noise_amp = 0.05;
    double common_noise_amp = 0.5;
    double sample_rate = SAMPLE_RATE_HZ;

    printf("\n【シミュレーション条件】\n");
    printf("  パルス周波数: %.1f MHz\n", freq / 1e6);
    printf("  立ち上がり/立ち下がり時間: %.0f ns\n", rise_time * 1e9);
    printf("  シミュレーション時間: %.1f ms\n", duration * 1e3);
    printf("  サンプリングレート: %.0f MHz\n", sample_rate / 1e6);
    printf("  期待パルス数: %.0f パルス\n", freq * duration);

    /* === 波形生成 === */
    DifferentialSample *pp_wave = malloc(MAX_SAMPLES * sizeof(DifferentialSample));
    DifferentialSample *np_wave = malloc(MAX_SAMPLES * sizeof(DifferentialSample));
    if (!pp_wave || !np_wave) {
        fprintf(stderr, "メモリ確保失敗\n");
        return 1;
    }

    int count = generate_differential_pulse(
        pp_wave, MAX_SAMPLES,
        freq, duration, rise_time,
        noise_amp, common_noise_amp, sample_rate, 42
    );
    shift_waveform(np_wave, pp_wave, count, 0.25);

    printf("  生成サンプル数: %d\n", count);

    /* === パルス検出器で処理 === */
    PulseDetector detector;
    pulse_detector_init(&detector, PULSE_MODE_CW_CCW);

    for (int i = 0; i < count; i++) {
        pulse_detector_feed(&detector, &pp_wave[i], &np_wave[i]);
    }

    print_pulse_summary(&detector);

    /* === ステッピングモータ駆動 === */
    printf("\n======================================================================\n");
    printf("【ステッピングモータ駆動シミュレーション】\n");
    printf("======================================================================\n");

    StepperMotor motor_full;
    stepper_init(&motor_full, STEPPER_MODE_FULLSTEP);
    stepper_set_current_limit(&motor_full, 1.0, 0.1);

    StepperMotor motor_half;
    stepper_init(&motor_half, STEPPER_MODE_HALFSTEP);
    stepper_set_current_limit(&motor_half, 1.0, 0.1);

    stepper_print_coil_table();

    printf("\n【ルステップモータ駆動（最初の20ステップ）】\n");
    printf("  初期状態:\n");
    stepper_print_state(&motor_full);

    int display_limit = 20;
    int pulse_applied = 0;
    for (size_t i = 0; i < detector.interpreter.history.count; i++) {
        PulseEvent *ev = &detector.interpreter.history.events[i];

        if (ev->direction > 0) {
            stepper_process_pulse(&motor_full, ev);
            pulse_applied++;

            if (pulse_applied <= display_limit) {
                printf("\n  パルス[%d] t=%.2fus:\n", pulse_applied, ev->t * 1e6);
                stepper_print_state(&motor_full);
            }
        }

        stepper_process_pulse(&motor_half, ev);

        if (pulse_applied >= 100) break;
    }

    /* === 最終状態サマリ === */
    printf("\n======================================================================\n");
    printf("【最終状態サマリ】\n");
    printf("======================================================================\n");

    double sim_time = detector.interpreter.history.count > 0 
                        ? detector.interpreter.history.events[detector.interpreter.history.count - 1].t 
                        : 0.0;

    printf("\n【フルステップモータ】\n");
    printf("  供給パルス数: %d\n", pulse_applied);
    stepper_print_state(&motor_full);
    printf("  回転速度: %.2f rpm（理論値: %.2f rpm @1MHz）\n",
           stepper_get_speed_rpm(&motor_full, sim_time),
           (1e6 / 200.0) * 60.0);

    printf("\n【ハーフステップモータ】\n");
    printf("  供給イベント数: %zu\n", detector.interpreter.history.count);
    stepper_print_state(&motor_half);
    printf("  回転速度: %.2f rpm（理論値: %.2f rpm @1MHz）\n",
           stepper_get_speed_rpm(&motor_half, sim_time),
           (1e6 / 400.0) * 60.0);

    /* 電流チョッピング確認 */
    printf("\n【電流ョッピング確認】\n");
    StepperMotor motor_chop;
    stepper_init(&motor_chop, STEPPER_MODE_FULLSTEP);
    stepper_set_current_limit(&motor_chop, 0.5, 0.1);
    motor_chop.coil_current_a = 300;
    motor_chop.coil_current_b = -300;
    printf("  チョッピング前: A=%+4d, B=%+4d\n", motor_chop.coil_current_a, motor_chop.coil_current_b);
    stepper_chop_current(&motor_chop);
    printf("  チョッピング後: A=%+4d, B=%+4d（制限値にクリップ）\n", 
           motor_chop.coil_current_a, motor_chop.coil_current_b);

    free(pp_wave);
    free(np_wave);

    printf("\n======================================================================\n");
    printf("シミュレーション完了\n");
    printf("======================================================================\n");

    return 0;
}
