/**
 * @file table_leveling_controller.c
 * @brief 4軸テーブル水平維持制御 メインループ
 *
 * 構成:
 *   IMU(BNO055) → ラズパイ → パルス列 → LECPAN1×4 → シリンダ×4
 *   RS485(Modbus) ← 各LECPAN1 D9000〜D9001（現在位置）
 *
 * 制御:
 *   高速ループ(10ms): IMU → PID → パルス出力 → 傾き補正
 *   低速ループ(500ms): RS485 → 各軸位置 → ストローク均等化バイアス計算
 *
 * コンパイル:
 *   make
 * 実行:
 *   sudo ./table_leveling_controller
 *
 * 依存:
 *   - libmodbus (sudo apt-get install libmodbus-dev)
 *   - pigpio    (sudo apt-get install pigpio libpigpio-dev)
 *   - i2c-dev   (ラズパイ標準)
 */

#include <stdio.h>
#include <stdlib.h>
#include <signal.h>
#include <time.h>
#include <unistd.h>
#include <math.h>
#include "pid_controller.h"
#include "imu_bno055.h"
#include "modbus_lecpa.h"
#include "pulse_output.h"

/* ============================================================================
 * 定数
 * ============================================================================ */
#define CONTROL_PERIOD_MS    10       /* 高速ループ: 10ms = 100Hz */
#define CONTROL_PERIOD_US    (CONTROL_PERIOD_MS * 1000)
#define BIAS_PERIOD_MS       500      /* 低速ループ: 500ms */
#define BIAS_PERIOD_CYCLES   (BIAS_PERIOD_MS / CONTROL_PERIOD_MS)

/* PIDゲイン（傾き制御） */
#define KP                   50.0
#define KI                   5.0
#define KD                   10.0
#define MAX_INTEGRAL         200.0
#define DEAD_BAND_DEG        0.1

/* ストローク均等化パラメータ */
#define K_BIAS               0.15      /* 均等化ゲイン */
#define BIAS_DEAD_BAND_MM    5.0      /* 不感帯 ±5mm */
#define STROKE_LIMIT_MM      200.0
#define WARNING_THRESHOLD_MM 150.0

/* 幾何パラメータ */
#define LEAD_MM              5.0
#define STEPS_PER_REV        200
#define MM_PER_STEP          (LEAD_MM / STEPS_PER_REV)

/* パルス出力パラメータ */
#define MAX_STEPS_PER_CYCLE  100
#define PULSE_INTERVAL_US    50        /* 50μs/パルス → 最大20kpps */

/* ハードウェア設定 */
#define I2C_DEVICE           "/dev/i2c-1"
#define BNO055_ADDR          0x28       /* ADR=LOW */
#define MODBUS_PORT          "/dev/ttyUSB0"
#define MODBUS_BAUD          38400

/* GPIO割り当て（PP=パルスプラス, DIR=方向） */
static const PulseChannelConfig GPIO_CONFIG[NUM_PULSE_CHANNELS] = {
    {4,  5},   /* FL: PP=GPIO4,  DIR=GPIO5  */
    {17, 6},   /* FR: PP=GPIO17, DIR=GPIO6  */
    {27, 13},  /* RL: PP=GPIO27, DIR=GPIO13 */
    {22, 19}   /* RR: PP=GPIO22, DIR=GPIO19 */
};

/* ModbusスレーブID（各軸のRS485アドレス） */
static const int MODBUS_IDS[NUM_AXES] = {1, 2, 3, 4};

/* ============================================================================
 * グローバル状態
 * ============================================================================ */
static volatile sig_atomic_t g_running = 1;

static IMUHandle g_imu;
static ModbusHandle g_modbus;
static PulseOutputHandle g_pulse;
static PIDController g_pid_pitch, g_pid_roll;

/* シリンダ状態 */
static int32_t g_cyl_pos[NUM_AXES] = {0};       /* RS485で読んだ現在位置 */
static int32_t g_cyl_cmd[NUM_AXES] = {0};       /* ラズパイの累積パルスカウンタ */
static double g_bias[NUM_AXES] = {0};           /* 均等化バイアス */
static bool g_bias_active = false;

/* 統計 */
static int g_cycle_count = 0;
static int g_bias_cycle_count = 0;

/* ============================================================================
 * シグナルハンドラ
 * ============================================================================ */
static void signal_handler(int sig) {
    (void)sig;
    g_running = 0;
}

/* ============================================================================
 * タイミングユーティリティ
 * ============================================================================ */
static long long get_time_us(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (long long)ts.tv_sec * 1000000LL + ts.tv_nsec / 1000;
}

static void sleep_until_us(long long target_us) {
    long long now = get_time_us();
    if (target_us > now) {
        usleep((useconds_t)(target_us - now));
    }
}

/* ============================================================================
 * ストローク均等化バイアス計算
 * ============================================================================ */
static void compute_bias(void) {
    /* RS485で全軸の現在位置を読み出し */
    if (modbus_read_all_positions(&g_modbus, g_cyl_pos) < 0) {
        fprintf(stderr, "compute_bias: Modbus read failed, skipping bias update\n");
        return;
    }

    /* 平均位置を計算 */
    double sum = 0;
    for (int i = 0; i < NUM_AXES; i++) sum += g_cyl_pos[i];
    double mean = sum / NUM_AXES;

    /* 各軸のバイアス = K_BIAS x (平均 - 自位置) */
    for (int i = 0; i < NUM_AXES; i++) {
        double diff_mm = (mean - g_cyl_pos[i]) * MM_PER_STEP;

        if (fabs(diff_mm) < BIAS_DEAD_BAND_MM) {
            g_bias[i] = 0.0;
        } else {
            g_bias[i] = K_BIAS * (diff_mm / MM_PER_STEP);
        }

        /* ストローク限界チェック */
        double current_mm = g_cyl_pos[i] * MM_PER_STEP;
        if (current_mm > WARNING_THRESHOLD_MM && g_bias[i] > 0) {
            printf("[警告] Axis%d 上限近傍(%.1fmm): 正方向バイアス抑制\n", i, current_mm);
            g_bias[i] *= 0.5;
        }
        if (current_mm < -WARNING_THRESHOLD_MM && g_bias[i] < 0) {
            printf("[警告] Axis%d 下限近傍(%.1fmm): 方向バイアス抑制\n", i, current_mm);
            g_bias[i] *= 0.5;
        }
    }

    g_bias_active = true;
    g_bias_cycle_count++;

    /* デバッグ出力 */
    printf("[Bias #%d] pos=[%+6ld,%+6ld,%+6ld,%+6ld] bias=[%+.1f,%+.1f,%+.1f,%+.1f]\n",
           g_bias_cycle_count,
           (long)g_cyl_pos[0], (long)g_cyl_pos[1], (long)g_cyl_pos[2], (long)g_cyl_pos[3],
           g_bias[0], g_bias[1], g_bias[2], g_bias[3]);
}

/* ============================================================================
 * 制御ループ
 * ============================================================================ */
static void control_loop(void) {
    /* 1. IMU読み取り */
    if (imu_read(&g_imu) < 0) {
        fprintf(stderr, "control_loop: IMU read failed\n");
    }

    /* 2. 傾きPID */
    double pitch_corr = pid_compute(&g_pid_pitch, 0.0, g_imu.pitch_deg, CONTROL_PERIOD_MS / 1000.0);
    double roll_corr  = pid_compute(&g_pid_roll,  0.0, g_imu.roll_deg,  CONTROL_PERIOD_MS / 1000.0);

    /* 3. 低速ループ: ストローク均等化バイア計算 */
    if (g_cycle_count % BIAS_PERIOD_CYCLES == 0) {
        compute_bias();
    }

    /* 4. 各シリンダの補正量（傾き補正 + 均等化バイアス） */
    int corr[NUM_AXES];
    corr[CH_FL] = (int)(+pitch_corr - roll_corr + g_bias[CH_FL]);
    corr[CH_FR] = (int)(+pitch_corr + roll_corr + g_bias[CH_FR]);
    corr[CH_RL] = (int)(-pitch_corr - roll_corr + g_bias[CH_RL]);
    corr[CH_RR] = (int)(-pitch_corr + roll_corr + g_bias[CH_RR]);

    /* 5. パルス出力制限 */
    int pulses[NUM_AXES];
    for (int i = 0; i < NUM_AXES; i++) {
        pulses[i] = corr[i];
        if (pulses[i] > MAX_STEPS_PER_CYCLE) pulses[i] = MAX_STEPS_PER_CYCLE;
        if (pulses[i] < -MAX_STEPS_PER_CYCLE) pulses[i] = -MAX_STEPS_PER_CYCLE;
    }

    /* 6. パルス出力 */
    pulse_send_all(&g_pulse, pulses, PULSE_INTERVAL_US);

    /* 7. 累積カウンタ更新 */
    for (int i = 0; i < NUM_AXES; i++) {
        g_cyl_cmd[i] += pulses[i];
    }

    g_cycle_count++;
}

/* ============================================================================
 * 初期化
 * ============================================================================ */
static int system_init(void) {
    printf("============================================================\n");
    printf("4軸テーブル水平維持制御 システム初期化\n");
    printf("============================================================\n");

    /* PID初期化 */
    pid_init(&g_pid_pitch, KP, KI, KD, MAX_INTEGRAL, DEAD_BAND_DEG);
    pid_init(&g_pid_roll,  KP, KI, KD, MAX_INTEGRAL, DEAD_BAND_DEG);
    printf("PID initialized: Kp=%.1f, Ki=%.1f, Kd=%.1f, dead_band=%.1f°\n",
           KP, KI, KD, DEAD_BAND_DEG);

    /* IMU初期化 */
    if (imu_init(&g_imu, I2C_DEVICE, BNO055_ADDR) < 0) {
        fprintf(stderr, "system_init: IMU initialization failed\n");
        return -1;
    }

    /* Modbus初期化 */
    if (modbus_init(&g_modbus, MODBUS_PORT, MODBUS_BAUD, MODBUS_IDS) < 0) {
        fprintf(stderr, "system_init: Modbus initialization failed\n");
        imu_close(&g_imu);
        return -1;
    }

    /* パルス出力初期化 */
    if (pulse_init(&g_pulse, GPIO_CONFIG) < 0) {
        fprintf(stderr, "system_init: Pulse output initialization failed\n");
        modbus_close(&g_modbus);
        imu_close(&g_imu);
        return -1;
    }

    /* 初期RS485読み出し */
    if (modbus_read_all_positions(&g_modbus, g_cyl_pos) == 0) {
        for (int i = 0; i < NUM_AXES; i++) {
            g_cyl_cmd[i] = g_cyl_pos[i];
        }
        printf("Initial positions: FL=%ld, FR=%ld, RL=%ld, RR=%ld\n",
               (long)g_cyl_pos[0], (long)g_cyl_pos[1],
               (long)g_cyl_pos[2], (long)g_cyl_pos[3]);
    }

    printf("\nSystem ready. Press Ctrl+C to stop.\n");
    printf("============================================================\n\n");
    return 0;
}

/* ============================================================================
 * 終了処理
 * ============================================================================ */
static void system_shutdown(void) {
    printf("\n============================================================\n");
    printf("システム終了処理\n");
    printf("============================================================\n");

    pulse_close(&g_pulse);
    modbus_close(&g_modbus);
    imu_close(&g_imu);

    printf("Total control cycles: %d\n", g_cycle_count);
    printf("Total bias updates:   %d\n", g_bias_cycle_count);
    printf("Final IMU: Pitch=%+.3f°, Roll=%+.3f°\n", g_imu.pitch_deg, g_imu.roll_deg);
    printf("Final positions (from RS485):\n");
    printf("  FL=%+6ld, FR=%+6ld, RL=%+6ld, RR=%+6ld (step)\n",
           (long)g_cyl_pos[0], (long)g_cyl_pos[1],
           (long)g_cyl_pos[2], (long)g_cyl_pos[3]);

    printf("\nShutdown complete.\n");
}

/* ============================================================================
 * メイン関数
 * ============================================================================ */
int main(int argc, char *argv[]) {
    (void)argc; (void)argv;

    signal(SIGINT, signal_handler);
    signal(SIGTERM, signal_handler);

    if (system_init() < 0) {
        fprintf(stderr, "System initialization failed. Exiting.\n");
        return 1;
    }

    long long next_time = get_time_us() + CONTROL_PERIOD_US;

    while (g_running) {
        control_loop();
        sleep_until_us(next_time);
        next_time += CONTROL_PERIOD_US;
    }

    system_shutdown();
    return 0;
}
