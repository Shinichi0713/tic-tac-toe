/**
 * @file lecpa_controller.c
 * @brief LECPAシリーズ電動アクチュエータ制御システム 実装
 *
 * 機能:
 *   - EKFによるIMU姿勢推定（ジャイロ+加速度計）
 *   - PID傾き制御（100Hz）
 *   - RS485 Modbusによるストローク均等化（2Hz）
 *   - pigpioによる4軸パルス出力
 *
 * コンパイル:
 *   gcc -o lecpa_controller lecpa_controller.c -lpigpio -lmodbus -li2c -lm -lrt -lpthread
 *
 * 実行:
 *   sudo ./lecpa_controller
 */

#include "lecpa_controller.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <unistd.h>
#include <signal.h>
#include <time.h>
#include <fcntl.h>
#include <sys/ioctl.h>
#include <linux/i2c-dev.h>
#include <modbus/modbus.h>
#include <pigpio.h>

/* ============================================================================
 * 内部定数
 * ============================================================================ */

static const int MODBUS_SLAVE_IDS[NUM_AXES] = {1, 2, 3, 4};

static const int GPIO_PP[NUM_AXES]   = {GPIO_FL_PP,  GPIO_FR_PP,  GPIO_RL_PP,  GPIO_RR_PP};
static const int GPIO_DIR[NUM_AXES]  = {GPIO_FL_DIR, GPIO_FR_DIR, GPIO_RL_DIR, GPIO_RR_DIR};

static const char *AXIS_NAME[NUM_AXES] = {"FL", "FR", "RL", "RR"};

/* BNO055レジスタ */
#define BNO055_CHIP_ID       0x00
#define BNO055_CHIP_ID_VAL   0xA0
#define BNO055_OPR_MODE      0x3D
#define BNO055_PWR_MODE      0x3E
#define BNO055_SYS_TRIGGER   0x3F
#define BNO055_ACC_DATA_X    0x08
#define BNO055_GYR_DATA_X    0x14
#define BNO055_EUL_HEADING   0x1A
#define BNO055_ACC_OFFSET_X  0x55
#define BNO055_GYR_OFFSET_X  0x61
#define MODE_CONFIG          0x00
#define MODE_NDOF            0x0C
#define MODE_IMU             0x08
#define PWR_MODE_NORMAL      0x00

/* Modbusレジスタ */
#define REG_CURRENT_POS_LO   9000
#define REG_CURRENT_POS_HI   9001

/* ============================================================================
 * タイミングユーティリティ
 * ============================================================================ */

static long long get_time_us(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (long long)ts.tv_sec * 1000000LL + ts.tv_nsec / 1000;
}

static void sleep_until_us(long long target) {
    long long now = get_time_us();
    if (target > now) {
        usleep((useconds_t)(target - now));
    }
}

/* ============================================================================
 * PID制御器
 * ============================================================================ */

static void pid_init_(PID *pid, double kp, double ki, double kd,
                      double max_i, double db) {
    pid->kp = kp; pid->ki = ki; pid->kd = kd;
    pid->integral = 0;
    pid->prev_error = 0;
    pid->max_integral = max_i;
    pid->dead_band = db;
}

static double pid_compute_(PID *pid, double sp, double pv, double dt) {
    double e = sp - pv;
    if (fabs(e) < pid->dead_band) e = 0;
    pid->integral += e * dt;
    if (pid->integral > pid->max_integral) pid->integral = pid->max_integral;
    if (pid->integral < -pid->max_integral) pid->integral = -pid->max_integral;
    double d = (e - pid->prev_error) / dt;
    pid->prev_error = e;
    return pid->kp * e + pid->ki * pid->integral + pid->kd * d;
}

/* ============================================================================
 * EKF（拡張カルマンフィルタ）
 * ============================================================================ */

static void ekf_init_(EKF *ekf, double dt) {
    ekf->dt = dt;
    ekf->roll = ekf->pitch = 0;
    ekf->roll_bias = ekf->pitch_bias = 0;
    memset(ekf->P, 0, sizeof(ekf->P));
    ekf->P[0][0] = ekf->P[1][1] = 1.0;
    ekf->P[2][2] = ekf->P[3][3] = 0.1;
    ekf->Q[0] = EKF_Q_ROLL;
    ekf->Q[1] = EKF_Q_PITCH;
    ekf->Q[2] = EKF_Q_ROLL_BIAS;
    ekf->Q[3] = EKF_Q_PITCH_BIAS;
    ekf->R = EKF_R_ACCEL;
    ekf->initialized = true;
}

static void ekf_predict_(EKF *ekf, double gx, double gy, double gz) {
    (void)gz;
    double dt = ekf->dt;
    double r = ekf->roll, p = ekf->pitch;
    double rb = ekf->roll_bias, pb = ekf->pitch_bias;

    /* 状態予測 */
    ekf->roll  += dt * (gx - rb);
    ekf->pitch += dt * (gy - pb);

    /* 共分散予測（簡易版: 対角のみ更新） */
    ekf->P[0][0] += ekf->Q[0];
    ekf->P[1][1] += ekf->Q[1];
    ekf->P[2][2] += ekf->Q[2];
    ekf->P[3][3] += ekf->Q[3];

    /* 角度ラップ */
    while (ekf->roll > M_PI) ekf->roll -= 2*M_PI;
    while (ekf->roll < -M_PI) ekf->roll += 2*M_PI;
    while (ekf->pitch > M_PI) ekf->pitch -= 2*M_PI;
    while (ekf->pitch < -M_PI) ekf->pitch += 2*M_PI;
}

static void ekf_update_(EKF *ekf, double ax, double ay, double az) {
    double r = ekf->roll, p = ekf->pitch;
    double cr = cos(r), sr = sin(r);
    double cp = cos(p), sp = sin(p);

    /* 観測予測 */
    double h[3] = {-sp, sr*cp, cr*cp};

    /* 正規化 */
    double norm = sqrt(ax*ax + ay*ay + az*az);
    if (norm < 1e-6) return;
    double z[3] = {ax/norm, ay/norm, az/norm};

    /* イノベーション */
    double y[3] = {z[0]-h[0], z[1]-h[1], z[2]-h[2]};

    /* 観測ヤコビアン（簡易） */
    double H[3][4] = {
        {0, -cp, 0, 0},
        {cr*cp, -sr*sp, 0, 0},
        {-sr*cp, -cr*sp, 0, 0}
    };

    /* S = H*P*H^T + R（簡易: スカラー近似） */
    double S = ekf->R;
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 2; j++) {
            S += H[i][j] * H[i][j] * ekf->P[j][j];
        }
    }
    if (fabs(S) < 1e-12) return;

    /* カルマンゲイン（簡易）と状態更新 */
    for (int j = 0; j < 2; j++) {
        double Kj = 0;
        for (int i = 0; i < 3; i++) Kj += H[i][j] * ekf->P[j][j] / S;
        if (j == 0) {
            ekf->roll += Kj * (y[0]*H[0][0] + y[1]*H[1][0] + y[2]*H[2][0]) / S * ekf->P[0][0];
        } else {
            ekf->pitch += Kj * (y[0]*H[0][1] + y[1]*H[1][1] + y[2]*H[2][1]) / S * ekf->P[1][1];
        }
    }

    /* 共分散更新（簡易） */
    ekf->P[0][0] *= 0.95;
    ekf->P[1][1] *= 0.95;
}

/* ============================================================================
 * BNO055 I2C
 * ============================================================================ */

static int bno055_write_byte(int fd, uint8_t reg, uint8_t val) {
    uint8_t buf[2] = {reg, val};
    return (write(fd, buf, 2) == 2) ? 0 : -1;
}

static int bno055_read_bytes(int fd, uint8_t reg, uint8_t *buf, int len) {
    if (write(fd, &reg, 1) != 1) return -1;
    return (read(fd, buf, len) == len) ? 0 : -1;
}

static int imu_init_(LECPA_System *sys) {
    sys->i2c_fd = open(I2C_DEV, O_RDWR);
    if (sys->i2c_fd < 0) {
        perror("imu_init: open i2c");
        return -1;
    }
    if (ioctl(sys->i2c_fd, I2C_SLAVE, BNO055_ADDR) < 0) {
        perror("imu_init: ioctl");
        close(sys->i2c_fd);
        return -1;
    }

    uint8_t chip_id;
    if (bno055_read_bytes(sys->i2c_fd, BNO055_CHIP_ID, &chip_id, 1) < 0 || chip_id != BNO055_CHIP_ID_VAL) {
        fprintf(stderr, "imu_init: BNO055 not found (ID=0x%02X)\n", chip_id);
        close(sys->i2c_fd);
        return -1;
    }

    /* リセット後にNDOFモードへ */
    bno055_write_byte(sys->i2c_fd, BNO055_OPR_MODE, MODE_CONFIG);
    usleep(20000);
    bno055_write_byte(sys->i2c_fd, BNO055_PWR_MODE, PWR_MODE_NORMAL);
    usleep(10000);
    bno055_write_byte(sys->i2c_fd, BNO055_OPR_MODE, MODE_NDOF);
    usleep(800000);  /* キャリブレーション待ち */

    printf("IMU initialized: BNO055 chip_id=0x%02X, mode=NDOF\n", chip_id);
    return 0;
}

static void imu_close_(LECPA_System *sys) {
    if (sys->i2c_fd >= 0) {
        close(sys->i2c_fd);
        sys->i2c_fd = -1;
    }
}

static int imu_read_raw_(LECPA_System *sys, double *ax, double *ay, double *az,
                         double *gx, double *gy, double *gz) {
    uint8_t buf[6];

    /* 加速度計 */
    if (bno055_read_bytes(sys->i2c_fd, BNO055_ACC_DATA_X, buf, 6) < 0) return -1;
    int16_t acc_x = (int16_t)((buf[1] << 8) | buf[0]);
    int16_t acc_y = (int16_t)((buf[3] << 8) | buf[2]);
    int16_t acc_z = (int16_t)((buf[5] << 8) | buf[4]);
    *ax = acc_x / 100.0;  /* m/s^2 */
    *ay = acc_y / 100.0;
    *az = acc_z / 100.0;

    /* ジャイロ */
    if (bno055_read_bytes(sys->i2c_fd, BNO055_GYR_DATA_X, buf, 6) < 0) return -1;
    int16_t gyr_x = (int16_t)((buf[1] << 8) | buf[0]);
    int16_t gyr_y = (int16_t)((buf[3] << 8) | buf[2]);
    int16_t gyr_z = (int16_t)((buf[5] << 8) | buf[4]);
    *gx = gyr_x * (M_PI / 180.0) / 16.0;  /* rad/s */
    *gy = gyr_y * (M_PI / 180.0) / 16.0;
    *gz = gyr_z * (M_PI / 180.0) / 16.0;

    return 0;
}

static int imu_read_euler_(LECPA_System *sys, double *heading, double *roll, double *pitch) {
    uint8_t buf[6];
    if (bno055_read_bytes(sys->i2c_fd, BNO055_EUL_HEADING, buf, 6) < 0) return -1;
    *heading = (int16_t)((buf[1] << 8) | buf[0]) / 16.0;
    *roll    = (int16_t)((buf[3] << 8) | buf[2]) / 16.0;
    *pitch   = (int16_t)((buf[5] << 8) | buf[4]) / 16.0;
    return 0;
}

/* ============================================================================
 * Modbus RS485
 * ============================================================================ */

static int modbus_init_(LECPA_System *sys) {
    modbus_t *ctx = modbus_new_rtu(MODBUS_DEV, MODBUS_BAUD, 'N', 8, 1);
    if (!ctx) {
        fprintf(stderr, "modbus_init: new_rtu failed\n");
        return -1;
    }
    modbus_set_response_timeout(ctx, 0, 300000);  /* 300ms */
    modbus_set_byte_timeout(ctx, 0, 100000);       /* 100ms */

    if (modbus_connect(ctx) == -1) {
        fprintf(stderr, "modbus_init: connect failed\n");
        modbus_free(ctx);
        return -1;
    }

    sys->modbus_ctx = ctx;
    printf("Modbus initialized: %s@%d\n", MODBUS_DEV, MODBUS_BAUD);
    printf("  Axis IDs: FL=%d, FR=%d, RL=%d, RR=%d\n",
           MODBUS_SLAVE_IDS[0], MODBUS_SLAVE_IDS[1],
           MODBUS_SLAVE_IDS[2], MODBUS_SLAVE_IDS[3]);
    return 0;
}

static void modbus_close_(LECPA_System *sys) {
    if (sys->modbus_ctx) {
        modbus_close((modbus_t *)sys->modbus_ctx);
        modbus_free((modbus_t *)sys->modbus_ctx);
        sys->modbus_ctx = NULL;
    }
}

static int modbus_read_pos_(LECPA_System *sys, int axis, int32_t *pos) {
    modbus_t *ctx = (modbus_t *)sys->modbus_ctx;
    modbus_set_slave(ctx, MODBUS_SLAVE_IDS[axis]);

    uint16_t regs[2];
    if (modbus_read_registers(ctx, REG_CURRENT_POS_LO, 2, regs) == -1) {
        return -1;
    }
    *pos = (int32_t)((regs[1] << 16) | regs[0]);
    return 0;
}

static int modbus_read_all_(LECPA_System *sys, int32_t pos[NUM_AXES]) {
    int err = 0;
    for (int i = 0; i < NUM_AXES; i++) {
        if (modbus_read_pos_(sys, i, &pos[i]) < 0) {
            pos[i] = sys->axes[i].position;  /* 前回値を保持 */
            err++;
        }
    }
    return err ? -1 : 0;
}

/* ============================================================================
 * pigpio パルス出力
 * ============================================================================ */

static int pulse_init_(void) {
    if (gpioInitialise() < 0) {
        fprintf(stderr, "pulse_init: pigpio failed\n");
        return -1;
    }
    for (int i = 0; i < NUM_AXES; i++) {
        gpioSetMode(GPIO_PP[i], PI_OUTPUT);
        gpioSetMode(GPIO_DIR[i], PI_OUTPUT);
        gpioWrite(GPIO_PP[i], 0);
        gpioWrite(GPIO_DIR[i], 0);
    }
    printf("Pulse output initialized: %d axes\n", NUM_AXES);
    return 0;
}

static void pulse_close_(void) {
    for (int i = 0; i < NUM_AXES; i++) {
        gpioWrite(GPIO_PP[i], 0);
        gpioWrite(GPIO_DIR[i], 0);
    }
    gpioTerminate();
}

static void pulse_send_axis_(int axis, int pulses, unsigned int interval_us) {
    if (pulses == 0) return;
    bool dir = (pulses >= 0);
    int n = abs(pulses);

    gpioWrite(GPIO_DIR[axis], dir ? 1 : 0);
    gpioDelay(5);  /* 方向確立 */

    for (int i = 0; i < n; i++) {
        gpioWrite(GPIO_PP[axis], 1);
        gpioDelay(interval_us / 2);
        gpioWrite(GPIO_PP[axis], 0);
        gpioDelay(interval_us / 2);
    }
}

static void pulse_send_all_(const int pulses[NUM_AXES], unsigned int interval_us) {
    /* 方向設定 */
    for (int i = 0; i < NUM_AXES; i++) {
        gpioWrite(GPIO_DIR[i], (pulses[i] >= 0) ? 1 : 0);
    }
    gpioDelay(5);

    /* 最大パルス数 */
    int max_n = 0;
    for (int i = 0; i < NUM_AXES; i++) {
        int n = abs(pulses[i]);
        if (n > max_n) max_n = n;
    }

    /* 各スップで同時出力 */
    for (int step = 0; step < max_n; step++) {
        for (int i = 0; i < NUM_AXES; i++) {
            if (step < abs(pulses[i])) {
                gpioWrite(GPIO_PP[i], 1);
            }
        }
        gpioDelay(interval_us / 2);
        for (int i = 0; i < NUM_AXES; i++) {
            gpioWrite(GPIO_PP[i], 0);
        }
        gpioDelay(interval_us / 2);
    }
}

/* ============================================================================
 * ストローク均等化
 * ============================================================================ */

static void compute_bias_(LECPA_System *sys) {
    int32_t pos[NUM_AXES];
    if (modbus_read_all_(sys, pos) < 0) {
        fprintf(stderr, "compute_bias: Modbus read failed\n");
        return;
    }

    /* 位置更新 */
    for (int i = 0; i < NUM_AXES; i++) {
        sys->axes[i].position = pos[i];
    }

    /* 平均位置 */
    double sum = 0;
    for (int i = 0; i < NUM_AXES; i++) sum += pos[i];
    double mean = sum / NUM_AXES;

    /* バイアス計算 */
    for (int i = 0; i < NUM_AXES; i++) {
        double diff_mm = (mean - pos[i]) * MM_PER_STEP;
        if (fabs(diff_mm) < BIAS_DEAD_MM) {
            sys->axes[i].bias = 0;
        } else {
            sys->axes[i].bias = K_BIAS * (diff_mm / MM_PER_STEP);
        }

        /* ストローク限界チェック */
        double mm = pos[i] * MM_PER_STEP;
        if (mm > WARNING_MM && sys->axes[i].bias > 0) {
            printf("[警告] %s 上限近傍(%.1fmm): バイアス抑制\n", AXIS_NAME[i], mm);
            sys->axes[i].bias *= 0.5;
        }
        if (mm < -WARNING_MM && sys->axes[i].bias < 0) {
            printf("[警告] %s 下限近傍(%.1fmm): バイアス抑制\n", AXIS_NAME[i], mm);
            sys->axes[i].bias *= 0.5;
        }
    }

    sys->bias_count++;
}

/* ============================================================================
 * テーブル運動学
 * ============================================================================ */

static void compute_table_tilt_(const LECPA_System *sys,
                                double *pitch_deg, double *roll_deg) {
    double h_fl = sys->axes[AXIS_FL].height_mm;
    double h_fr = sys->axes[AXIS_FR].height_mm;
    double h_rl = sys->axes[AXIS_RL].height_mm;
    double h_rr = sys->axes[AXIS_RR].height_mm;

    double h_front = (h_fl + h_fr) / 2.0;
    double h_rear  = (h_rl + h_rr) / 2.0;
    double h_left  = (h_fl + h_rl) / 2.0;
    double h_right = (h_fr + h_rr) / 2.0;

    *pitch_deg = atan2(h_front - h_rear, TABLE_DEPTH_MM) * 180.0 / M_PI;
    *roll_deg  = atan2(h_right - h_left, TABLE_WIDTH_MM) * 180.0 / M_PI;
}

/* ============================================================================
 * 制御周期
 * ============================================================================ */

void lecpa_control_cycle(LECPA_System *sys) {
    double ax, ay, az, gx, gy, gz;

    /* 1. IMU読み取り */
    if (imu_read_raw_(sys, &ax, &ay, &az, &gx, &gy, &gz) < 0) {
        fprintf(stderr, "Cycle %d: IMU read failed\n", sys->cycle_count);
    }

    /* 2. EKF予測・更新 */
    ekf_predict_(&sys->ekf, gx, gy, gz);
    double norm = sqrt(ax*ax + ay*ay + az*az);
    if (fabs(norm - 9.80665) < 1.47) {  /* 1g±0.15g */
        ekf_update_(&sys->ekf, ax, ay, az);
    }

    sys->ekf_roll_deg  = sys->ekf.roll * 180.0 / M_PI;
    sys->ekf_pitch_deg = sys->ekf.pitch * 180.0 / M_PI;

    /* 3. PID傾き補正（EKF出力を使用） */
    double dt = CONTROL_PERIOD_S;
    double pitch_corr = pid_compute_(&sys->pid_pitch, 0.0, sys->ekf_pitch_deg, dt);
    double roll_corr  = pid_compute_(&sys->pid_roll,  0.0, sys->ekf_roll_deg,  dt);

    /* 4. ストローク均等化（低速ループ） */
    if (sys->cycle_count % BIAS_PERIOD_CYCLES == 0) {
        compute_bias_(sys);
    }

    /* 5. 各軸パルス計算 */
    int pulses[NUM_AXES];
    pulses[AXIS_FL] = (int)(+pitch_corr - roll_corr + sys->axes[AXIS_FL].bias);
    pulses[AXIS_FR] = (int)(+pitch_corr + roll_corr + sys->axes[AXIS_FR].bias);
    pulses[AXIS_RL] = (int)(-pitch_corr - roll_corr + sys->axes[AXIS_RL].bias);
    pulses[AXIS_RR] = (int)(-pitch_corr + roll_corr + sys->axes[AXIS_RR].bias);

    /* 6. リミット */
    for (int i = 0; i < NUM_AXES; i++) {
        if (pulses[i] > MAX_STEPS_PER_CYCLE) pulses[i] = MAX_STEPS_PER_CYCLE;
        if (pulses[i] < -MAX_STEPS_PER_CYCLE) pulses[i] = -MAX_STEPS_PER_CYCLE;
        sys->axes[i].pulse_out = pulses[i];
        sys->axes[i].dir = (pulses[i] >= 0);
    }

    /* 7. パルス出力 */
    pulse_send_all_(pulses, PULSE_INTERVAL_US);

    /* 8. 累積更新 */
    for (int i = 0; i < NUM_AXES; i++) {
        sys->axes[i].cmd_accum += pulses[i];
        sys->axes[i].height_mm = sys->axes[i].cmd_accum * MM_PER_STEP;
    }

    /* 9. テーブル傾き計算 */
    compute_table_tilt_(sys, &sys->table_pitch_deg, &sys->table_roll_deg);

    sys->cycle_count++;
}

/* ============================================================================
 * 初期化・終了
 * ============================================================================ */

int lecpa_init(LECPA_System *sys) {
    memset(sys, 0, sizeof(*sys));
    sys->i2c_fd = -1;
    sys->running = true;

    printf("============================================================\n");
    printf("LECPA 4軸テーブル水平維持制御システム\n");
    printf("============================================================\n");
    printf("制御周期: %d ms (%d Hz)\n", CONTROL_PERIOD_MS, CONTROL_HZ);
    printf("均等化周期: %d ms\n", BIAS_PERIOD_MS);
    printf("PID: Kp=%.1f Ki=%.1f Kd=%.1f\n", PID_KP, PID_KI, PID_KD);
    printf("EKF: Q=[%.4f,%.4f,%.4f,%.4f] R=%.2f\n",
           EKF_Q_ROLL, EKF_Q_PITCH, EKF_Q_ROLL_BIAS, EKF_Q_PITCH_BIAS, EKF_R_ACCEL);
    printf("機械: リード=%.1fmm, %.3fmm/step\n", LEAD_MM, MM_PER_STEP);
    printf("------------------------------------------------------------\n");

    /* PID初期化 */
    pid_init_(&sys->pid_pitch, PID_KP, PID_KI, PID_KD, PID_MAX_I, PID_DEAD_BAND);
    pid_init_(&sys->pid_roll,  PID_KP, PID_KI, PID_KD, PID_MAX_I, PID_DEAD_BAND);

    /* EKF初期化 */
    ekf_init_(&sys->ekf, CONTROL_PERIOD_S);

    /* ハードウェア初期化 */
    if (imu_init_(sys) < 0) {
        fprintf(stderr, "IMU initialization failed\n");
        return -1;
    }
    if (modbus_init_(sys) < 0) {
        fprintf(stderr, "Modbus initialization failed\n");
        imu_close_(sys);
        return -1;
    }
    if (pulse_init_() < 0) {
        fprintf(stderr, "Pulse output initialization failed\n");
        modbus_close_(sys);
        imu_close_(sys);
        return -1;
    }

    /* 初期位置読み出し */
    int32_t init_pos[NUM_AXES];
    if (modbus_read_all_(sys, init_pos) == 0) {
        for (int i = 0; i < NUM_AXES; i++) {
            sys->axes[i].position = init_pos[i];
            sys->axes[i].cmd_accum = init_pos[i];
            sys->axes[i].height_mm = init_pos[i] * MM_PER_STEP;
        }
        printf("初期位置: FL=%ld FR=%ld RL=%ld RR=%ld (step)\n",
               (long)init_pos[0], (long)init_pos[1],
               (long)init_pos[2], (long)init_pos[3]);
    }

    printf("------------------------------------------------------------\n");
    printf("システム起動完了。Ctrl+Cで停止\n");
    printf("============================================================\n\n");
    return 0;
}

void lecpa_shutdown(LECPA_System *sys) {
    printf("\n============================================================\n");
    printf("システム終了\n");
    printf("============================================================\n");

    pulse_close_();
    modbus_close_(sys);
    imu_close_(sys);

    printf("総制御周期: %d\n", sys->cycle_count);
    printf("均等化更新: %d\n", sys->bias_count);
    printf("最終傾き(IMU):  pitch=%+.3f°, roll=%+.3f°\n", sys->ekf_pitch_deg, sys->ekf_roll_deg);
    printf("最終傾き(計算): pitch=%+.3f°, roll=%+.3f°\n", sys->table_pitch_deg, sys->table_roll_deg);
    printf("最終位置:\n");
    for (int i = 0; i < NUM_AXES; i++) {
        printf("  %s: %+6ld step (%+7.2f mm)\n",
               AXIS_NAME[i], (long)sys->axes[i].position, sys->axes[i].height_mm);
    }
    printf("============================================================\n");
}

/* ============================================================================
 * 状態取得
 * ============================================================================ */

void lecpa_get_tilt(const LECPA_System *sys, double *pitch_deg, double *roll_deg) {
    if (pitch_deg) *pitch_deg = sys->ekf_pitch_deg;
    if (roll_deg)  *roll_deg  = sys->ekf_roll_deg;
}

void lecpa_get_positions(const LECPA_System *sys, double heights_mm[NUM_AXES]) {
    for (int i = 0; i < NUM_AXES; i++) {
        heights_mm[i] = sys->axes[i].height_mm;
    }
}

void lecpa_print_status(const LECPA_System *sys) {
    printf("t=%6.2f | IMU: p=%+6.2f r=%+6.2f | Table: p=%+6.2f r=%+6.2f | ",
           sys->cycle_count * CONTROL_PERIOD_S,
           sys->ekf_pitch_deg, sys->ekf_roll_deg,
           sys->table_pitch_deg, sys->table_roll_deg);
    for (int i = 0; i < NUM_AXES; i++) {
        printf("%s=%+5d ", AXIS_NAME[i], sys->axes[i].pulse_out);
    }
    printf("\n");
}

/* ============================================================================
 * メイン
 * ============================================================================ */

static volatile sig_atomic_t g_running = 1;

static void sig_handler(int sig) {
    (void)sig;
    g_running = 0;
}

int main(int argc, char *argv[]) {
    (void)argc; (void)argv;

    signal(SIGINT, sig_handler);
    signal(SIGTERM, sig_handler);

    LECPA_System sys;
    if (lecpa_init(&sys) < 0) {
        fprintf(stderr, "システム初期化失敗\n");
        return 1;
    }

    long long next_time = get_time_us() + CONTROL_PERIOD_MS * 1000LL;
    int print_interval = CONTROL_HZ;  /* 1秒ごと */

    while (g_running && sys.running) {
        lecpa_control_cycle(&sys);

        if (sys.cycle_count % print_interval == 0) {
            lecpa_print_status(&sys);
        }

        sleep_until_us(next_time);
        next_time += CONTROL_PERIOD_MS * 1000LL;
    }

    lecpa_shutdown(&sys);
    return 0;
}
