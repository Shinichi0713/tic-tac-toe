/**
 * @file ekf_test.c
 * @brief EKFテスト・デモプログラム
 *
 * シミュレーション用のIMUデータを生成し、EKFで姿勢を推定します。
 * コンパイル:
 *   gcc -o ekf_test ekf_test.c ekf_imu.c -lm
 * 実行:
 *   ./ekf_test
 */

#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include "ekf_imu.h"

/* 乱数 */
static unsigned int rng_seed = 12345;
static double randn(double mean, double std) {
    rng_seed = rng_seed * 1103515245 + 12345;
    double u1 = ((double)(rng_seed & 0x7FFF)) / 32768.0;
    rng_seed = rng_seed * 1103515245 + 12345;
    double u2 = ((double)(rng_seed & 0x7FFF)) / 32768.0;
    double z = sqrt(-2.0 * log(u1 + 1e-10)) * cos(2.0 * M_PI * u2);
    return mean + std * z;
}

/**
 * @brief 真の姿勢から加速度計・ジャイロのシミュレーションデータを生成
 *
 * @param true_roll   真のロール角 (rad)
 * @param true_pitch  真のピッチ角 (rad)
 * @param ax, ay, az  加速度計出力 (g, ポインタ)
 * @param gx, gy, gz  ジャイロ出力 (rad/s, ポインタ)
 * @param gyro_bias_r ジャイロロールバイアス (rad/s)
 * @param gyro_bias_p ジャイロピッチバイアス (rad/s)
 */
static void generate_imu_data(double true_roll, double true_pitch,
                              double *ax, double *ay, double *az,
                              double *gx, double *gy, double *gz,
                              double gyro_bias_r, double gyro_bias_p) {
    /* 重力ベクトルをボディ座標系に変換 */
    double cr = cos(true_roll), sr = sin(true_roll);
    double cp = cos(true_pitch), sp = sin(true_pitch);

    /* 重力 [0, 0, 1] をボディ座標系で表現 */
    double g_body_x = -sp;
    double g_body_y = sr * cp;
    double g_body_z = cr * cp;

    /* 加速度計ノイズ */
    double accel_noise = 0.02;  /* g */
    *ax = g_body_x + randn(0, accel_noise);
    *ay = g_body_y + randn(0, accel_noise);
    *az = g_body_z + randn(0, accel_noise);

    /* ジャイロ: 真の角速度 + バイアス + ノイズ */
    double gyro_noise = 0.005;  /* rad/s */
    *gx = 0.0 + gyro_bias_r + randn(0, gyro_noise);  /* 静的なら角速度=0 */
    *gy = 0.0 + gyro_bias_p + randn(0, gyro_noise);
    *gz = 0.0 + randn(0, gyro_noise);
}

int main(void) {
    printf("============================================================\n");
    printf("EKF IMU テスト / デモ\n");
    printf("============================================================\n");

    /* EKF初期化 */
    EKF_IMU ekf;
    double dt = 0.01;  /* 10ms = 100Hz */
    if (ekf_init(&ekf, dt) < 0) {
        fprintf(stderr, "EKF初期化失敗\n");
        return 1;
    }

    /* 真の姿勢（シミュレーション） */
    double true_roll  = 2.0  * M_PI / 180.0;   /* +2° */
    double true_pitch = -1.5 * M_PI / 180.0;   /* -1.5° */

    /* ジャイロバイアス（シミュレーション） */
    double true_gyro_bias_r = 0.02 * M_PI / 180.0;  /* +0.02 deg/s */
    double true_gyro_bias_p = -0.01 * M_PI / 180.0; /* -0.01 deg/s */

    printf("真の姿勢:   roll=%+.3f°, pitch=%+.3f°\n",
           true_roll * 180.0 / M_PI, true_pitch * 180.0 / M_PI);
    printf("真のバイアス: roll=%+.4f°/s, pitch=%+.4f°/s\n",
           true_gyro_bias_r * 180.0 / M_PI, true_gyro_bias_p * 180.0 / M_PI);
    printf("サンプリング: %.0f Hz (dt=%.3f s)\n", 1.0/dt, dt);
    printf("\n");

    int total_samples = 500;  /* 5秒分 */
    int print_interval = 50;  /* 0.5秒ごとに表示 */

    printf("間(s) | 真roll(°) | 推定roll(°) | 真pitch(°) | 推定pitch(°) | roll_bias(°/s) | pitch_bias(°/s)\n");
    printf("--------+-----------+-------------+------------+--------------+----------------+------------------\n");

    for (int i = 0; i < total_samples; i++) {
        /* IMUデータ生成 */
        double ax, ay, az, gx, gy, gz;
        generate_imu_data(true_roll, true_pitch, &ax, &ay, &az, &gx, &gy, &gz,
                          true_gyro_bias_r, true_gyro_bias_p);

        /* EKF予測（ジャイロ入力） */
        ekf_predict(&ekf, gx, gy, gz);

        /* EKF更新（加速度計入力、安全モード） */
        double threshold = 0.15;  /* 15% deviation from 1g */
        bool updated = ekf_update_safe(&ekf, ax, ay, az, threshold);

        /* 結果表示 */
        if (i % print_interval == 0 || i == total_samples - 1) {
            double est_roll, est_pitch;
            double est_bias_r, est_bias_p;
            ekf_get_angles_deg(&ekf, &est_roll, &est_pitch);
            ekf_get_bias_dps(&ekf, &est_bias_r, &est_bias_p);

            printf("%6.2f  | %+8.3f  | %+11.3f | %+10.3f | %+12.3f | %+14.4f | %+16.4f %c\n",
                   i * dt,
                   true_roll * 180.0 / M_PI, est_roll,
                   true_pitch * 180.0 / M_PI, est_pitch,
                   est_bias_r, est_bias_p,
                   updated ? ' ' : '*');  /* * = update skipped */
        }
    }

    /* 最終結果 */
    double final_roll, final_pitch;
    double final_bias_r, final_bias_p;
    ekf_get_angles_deg(&ekf, &final_roll, &final_pitch);
    ekf_get_bias_dps(&ekf, &final_bias_r, &final_bias_p);

    printf("\n============================================================\n");
    printf("【最終結果】\n");
    printf("============================================================\n");
    printf("真の姿勢:   roll=%+.4f°, pitch=%+.4f°\n",
           true_roll * 180.0 / M_PI, true_pitch * 180.0 / M_PI);
    printf("推定姿勢:   roll=%+.4f°, pitch=%+.4f°\n", final_roll, final_pitch);
    printf("ロール誤差: %+.4f°\n", final_roll - true_roll * 180.0 / M_PI);
    printf("ピッチ誤差: %+.4f°\n", final_pitch - true_pitch * 180.0 / M_PI);
    printf("\n真のバイアス:   roll=%+.4f°/s, pitch=%+.4f°/s\n",
           true_gyro_bias_r * 180.0 / M_PI, true_gyro_bias_p * 180.0 / M_PI);
    printf("推定バイアス:   roll=%+.4f°/s, pitch=%+.4f°/s\n", final_bias_r, final_bias_p);

    return 0;
}
