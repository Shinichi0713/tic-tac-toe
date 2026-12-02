/**
 * @file ekf_imu.h
 * @brief 6軸IMU用拡張カルマンフィルタ（EKF）ヘッダ
 *
 * BNO055等の加速度計（3軸）+ ジャイロ（3軸）から、
 * ピッチ角・ロール角およびジャイロバイアスを推定します。
 *
 * 状態ベクトル x = [roll, pitch, roll_bias, pitch_bias]^T
 *   roll:       ロール角 (rad)
 *   pitch:      ピッチ角 (rad)
 *   roll_bias:  ロール軸ジャイロバイアス (rad/s)
 *   pitch_bias: ピッチ軸ジャイロバイアス (rad/s)
 *
 * 観測ベクトル z = [ax, ay, az]^T （加速度計生データ、重力単位に正規化）
 *
 * テーブル水平維持用途では、ヨー角は不要なため2軸姿勢推定とします。
 */

#ifndef EKF_IMU_H
#define EKF_IMU_H

#include <stdbool.h>

/* 状態ベクトル次元 */
#define EKF_STATE_DIM   4
/* 観測ベクトル次元（加速度計3軸） */
#define EKF_MEAS_DIM    3

typedef struct {
    /* 状態ベクトル x[4] */
    double roll;        /* ロール角 (rad) */
    double pitch;       /* ピッチ角 (rad) */
    double roll_bias;   /* ロール軸ジャイロバイアス (rad/s) */
    double pitch_bias;  /* ピッチ軸ジャイロバイアス (rad/s) */

    /* 誤差共分散行列 P[4x4] */
    double P[EKF_STATE_DIM][EKF_STATE_DIM];

    /* プロセスノイズ共分散 Q[4x4]（対角のみ使用） */
    double Q_roll;      /* ロール角プロセスノイズ */
    double Q_pitch;     /* ピッチ角プロセスノイズ */
    double Q_roll_bias; /* ロールバイアスプロセスノイズ */
    double Q_pitch_bias;/* ピッチバイアスプロセスノイズ */

    /* 観測ノイズ共分散 R[3x3]（対角のみ使用） */
    double R_accel;     /* 加速度計観測ノイズ */

    /* サンプリング周期 (s) */
    double dt;

    /* 初期化済みフラグ */
    bool initialized;
} EKF_IMU;

/**
 * @brief EKF初期化
 * @param ekf    EKFハンドル
 * @param dt     サンプリング周期 (s)
 * @return 0=成功
 */
int ekf_init(EKF_IMU *ekf, double dt);

/**
 * @brief EKF予測ステップ（ジャイロ入力）
 * @param ekf      EKFハンドル
 * @param gyro_x   ジャイロX軸生データ (rad/s)
 * @param gyro_y   ジャイロY軸生デー (rad/s)
 * @param gyro_z   ジャイロZ軸生データ (rad/s)
 *
 * ジャイロの角速度から、状態（姿勢+バイアス）を予測します。
 */
void ekf_predict(EKF_IMU *ekf, double gyro_x, double gyro_y, double gyro_z);

/**
 * @brief EKF更新ステップ（加速度計入力）
 * @param ekf    EKFハンドル
 * @param ax     加速度計X軸生データ (m/s^2 または g)
 * @param ay     加速度計Y軸生データ
 * @param az     加速度計Z軸生データ
 *
 * 加速度計の重力ベクトル観測から、姿勢を修正します。
 * 高速な動的加速度がある場合、観測をスキップすることを推奨します。
 */
void ekf_update(EKF_IMU *ekf, double ax, double ay, double az);

/**
 * @brief EKF更新ステップ（加速度計ノルムチェック付き）
 * @param ekf         EKFハンドル
 * @param ax, ay, az  加速度計生データ
 * @param threshold   ノルム閾値（例: 0.15g = 1.47 m/s^2）
 * @return true=更新実行, false=動的加速度検出でスキップ
 *
 * 加速度ノルムが1g±thresholdを超える場合、外部加速度と判断して更新をスキップします。
 */
bool ekf_update_safe(EKF_IMU *ekf, double ax, double ay, double az, double threshold);

/**
 * @brief 推定された角度をdegで取得
 * @param ekf         EKFハンドル
 * @param roll_deg    ロール角出力 (deg)
 * @param pitch_deg   ピッチ角出力 (deg)
 */
void ekf_get_angles_deg(const EKF_IMU *ekf, double *roll_deg, double *pitch_deg);

/**
 * @brief 推定されたジャイロバイアスをdeg/sで取得
 * @param ekf              EKFハンル
 * @param roll_bias_dps    ロールバイアス出力 (deg/s)
 * @param pitch_bias_dps   ピッチバイアス出力 (deg/s)
 */
void ekf_get_bias_dps(const EKF_IMU *ekf, double *roll_bias_dps, double *pitch_bias_dps);

/**
 * @brief EKFリセット
 * @param ekf  EKFハンドル
 */
void ekf_reset(EKF_IMU *ekf);

#endif
