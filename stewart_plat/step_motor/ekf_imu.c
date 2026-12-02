/**
 * @file ekf_imu.c
 * @brief 6軸IMU用拡張カルマンフィルタ（EKF）実装
 *
 * 状態ベクトル x = [roll, pitch, roll_bias, pitch_bias]^T
 *
 * 予測ステップ（ジャイロ）:
 *   roll  += dt * (gyro_x - roll_bias)
 *   pitch += dt * (gyro_y - pitch_bias)
 *   （バイアスはランムウォークと仮定）
 *
 * 更新ステップ（加速度計）:
 *   観測予測 h(x) = 重力方向ベクトル（ボディ座標系）
 *   h(x) = [ -sin(pitch),
 *             sin(roll)*cos(pitch),
 *             cos(roll)*cos(pitch) ]^T
 *
 *   観測 z = [ax, ay, az]^T / ||[ax,ay,az]|| （正規化重力ベクトル）
 *
 *   イノベーション: y = z - h(x)
 *   カルマンゲイン: K = P * H^T * (H * P * H^T + R)^-1
 *   状態更新: x = x + K * y
 *   共分散更新: P = (I - K*H) * P
 *
 * 外部ライブラリ不要。行列演算は4x4/4x3/3x3の簡易実装。
 */

#include "ekf_imu.h"
#include <math.h>
#include <string.h>
#include <stdio.h>

/* 円周率 */
#define RAD2DEG (180.0 / M_PI)
#define DEG2RAD (M_PI / 180.0)

/* ============================================================================
 * 行列演算ヘルパー（簡易実装）
 * ============================================================================ */

/**
 * @brief 4x4行列と4x1ベクトルの乗算: y = A * x
 */
static void mat4x4_vec4_mult(const double A[4][4], const double x[4], double y[4]) {
    for (int i = 0; i < 4; i++) {
        y[i] = 0.0;
        for (int j = 0; j < 4; j++) {
            y[i] += A[i][j] * x[j];
        }
    }
}

/**
 * @brief 4x4行列の乗算: C = A * B
 */
static void mat4x4_mult(const double A[4][4], const double B[4][4], double C[4][4]) {
    for (int i = 0; i < 4; i++) {
        for (int j = 0; j < 4; j++) {
            C[i][j] = 0.0;
            for (int k = 0; k < 4; k++) {
                C[i][j] += A[i][k] * B[k][j];
            }
        }
    }
}

/**
 * @brief 4x4行列の転置: B = A^T
 */
static void mat4x4_transpose(const double A[4][4], double B[4][4]) {
    for (int i = 0; i < 4; i++) {
        for (int j = 0; j < 4; j++) {
            B[i][j] = A[j][i];
        }
    }
}

/**
 * @brief 4x4単位行列
 */
static void mat4x4_eye(double A[4][4]) {
    for (int i = 0; i < 4; i++) {
        for (int j = 0; j < 4; j++) {
            A[i][j] = (i == j) ? 1.0 : 0.0;
        }
    }
}

/**
 * @brief 3x3行列の逆行列（コファクター展）
 * @return 0=成功, -1=特異行列
 */
static int mat3x3_inv(const double A[3][3], double Ainv[3][3]) {
    double det = A[0][0]*(A[1][1]*A[2][2] - A[1][2]*A[2][1])
               - A[0][1]*(A[1][0]*A[2][2] - A[1][2]*A[2][0])
               + A[0][2]*(A[1][0]*A[2][1] - A[1][1]*A[2][0]);

    if (fabs(det) < 1e-12) {
        return -1;  /* 特異行列 */
    }

    double inv_det = 1.0 / det;

    Ainv[0][0] =  (A[1][1]*A[2][2] - A[1][2]*A[2][1]) * inv_det;
    Ainv[0][1] = -(A[0][1]*A[2][2] - A[0][2]*A[2][1]) * inv_det;
    Ainv[0][2] =  (A[0][1]*A[1][2] - A[0][2]*A[1][1]) * inv_det;
    Ainv[1][0] = -(A[1][0]*A[2][2] - A[1][2]*A[2][0]) * inv_det;
    Ainv[1][1] =  (A[0][0]*A[2][2] - A[0][2]*A[2][0]) * inv_det;
    Ainv[1][2] = -(A[0][0]*A[1][2] - A[0][2]*A[1][0]) * inv_det;
    Ainv[2][0] =  (A[1][0]*A[2][1] - A[1][1]*A[2][0]) * inv_det;
    Ainv[2][1] = -(A[0][0]*A[2][1] - A[0][1]*A[2][0]) * inv_det;
    Ainv[2][2] =  (A[0][0]*A[1][1] - A[0][1]*A[1][0]) * inv_det;

    return 0;
}

/**
 * @brief 4x3行列と3x3行列の乗算: C = A * B
 */
static void mat4x3_mat3x3_mult(const double A[4][3], const double B[3][3], double C[4][3]) {
    for (int i = 0; i < 4; i++) {
        for (int j = 0; j < 3; j++) {
            C[i][j] = 0.0;
            for (int k = 0; k < 3; k++) {
                C[i][j] += A[i][k] * B[k][j];
            }
        }
    }
}

/**
 * @brief 3x4行列と4x1ベクトルの乗算: y = A * x
 */
static void mat3x4_vec4_mult(const double A[3][4], const double x[4], double y[3]) {
    for (int i = 0; i < 3; i++) {
        y[i] = 0.0;
        for (int j = 0; j < 4; j++) {
            y[i] += A[i][j] * x[j];
        }
    }
}

/**
 * @brief 4x3行列と3x1ベクトルの乗算: y = A * x
 */
static void mat4x3_vec3_mult(const double A[4][3], const double x[3], double y[4]) {
    for (int i = 0; i < 4; i++) {
        y[i] = 0.0;
        for (int j = 0; j < 3; j++) {
            y[i] += A[i][j] * x[j];
        }
    }
}

/**
 * @brief 3x4行列と4x4行列の乗算: C = A * B
 */
static void mat3x4_mat4x4_mult(const double A[3][4], const double B[4][4], double C[3][4]) {
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 4; j++) {
            C[i][j] = 0.0;
            for (int k = 0; k < 4; k++) {
                C[i][j] += A[i][k] * B[k][j];
            }
        }
    }
}

/**
 * @brief 4x4行列と4x3行列の乗算: C = A * B
 */
static void mat4x4_mat4x3_mult(const double A[4][4], const double B[4][3], double C[4][3]) {
    for (int i = 0; i < 4; i++) {
        for (int j = 0; j < 3; j++) {
            C[i][j] = 0.0;
            for (int k = 0; k < 4; k++) {
                C[i][j] += A[i][k] * B[k][j];
            }
        }
    }
}

/* ============================================================================
 * EKF初期化
 * ============================================================================ */

int ekf_init(EKF_IMU *ekf, double dt) {
    if (dt <= 0.0) {
        fprintf(stderr, "ekf_init: dt must be positive\n");
        return -1;
    }

    ekf->dt = dt;

    /* 状態初期化（水平、バイアスゼロ） */
    ekf->roll = 0.0;
    ekf->pitch = 0.0;
    ekf->roll_bias = 0.0;
    ekf->pitch_bias = 0.0;

    /* 共分散行列 P = diag([1, 1, 0.1, 0.1]) (rad^2, (rad/s)^2) */
    for (int i = 0; i < EKF_STATE_DIM; i++) {
        for (int j = 0; j < EKF_STATE_DIM; j++) {
            ekf->P[i][j] = 0.0;
        }
    }
    ekf->P[0][0] = 1.0;   /* roll */
    ekf->P[1][1] = 1.0;   /* pitch */
    ekf->P[2][2] = 0.1;   /* roll_bias */
    ekf->P[3][3] = 0.1;   /* pitch_bias */

    /* プロセスノイズ Q（経験値） */
    ekf->Q_roll = 0.001;       /* rad^2 */
    ekf->Q_pitch = 0.001;
    ekf->Q_roll_bias = 0.0001;  /* (rad/s)^2 */
    ekf->Q_pitch_bias = 0.0001;

    /* 観測ノイズ R（加速度計ノイズ、経験値） */
    ekf->R_accel = 0.05;  /* g^2 */

    ekf->initialized = true;
    return 0;
}

/* ============================================================================
 * EKF予測ステップ（ジャイロ入力）
 * ============================================================================ */

void ekf_predict(EKF_IMU *ekf, double gyro_x, double gyro_y, double gyro_z) {
    (void)gyro_z;  /* ヨー角は推定しないため未使用 */

    if (!ekf->initialized) return;

    double dt = ekf->dt;
    double roll = ekf->roll;
    double pitch = ekf->pitch;
    double roll_bias = ekf->roll_bias;
    double pitch_bias = ekf->pitch_bias;

    /* ---- 1. 状態予測 x = f(x, u) ---- */
    /* ロール・ピッチ角速度（バイアス補償済み） */
    double roll_rate = gyro_x - roll_bias;
    double pitch_rate = gyro_y - pitch_bias;

    /* オイラー角積分（小角度近似） */
    ekf->roll += dt * roll_rate;
    ekf->pitch += dt * pitch_rate;

    /* バイアスはランダムウォーク（変化なし、プロセスノイズで表現） */
    /* roll_bias, pitch_bias はそのまま */

    /* ---- 2. 状態遷移ヤコビアン F = df/dx ---- */
    /*
     * F = I + dt * [[0, 0, -1,  0],
     *               [0, 0,  0, -1],
     *               [0, 0,  0,  0],
     *               [0, 0,  0,  0]]
     */
    double F[4][4];
    mat4x4_eye(F);
    F[0][2] = -dt;
    F[1][3] = -dt;

    /* ---- 3. 共分散予測 P = F * P * F^T + Q ---- */
    double FP[4][4];
    mat4x4_mult(F, ekf->P, FP);

    double FT[4][4];
    mat4x4_transpose(F, FT);

    double FPFT[4][4];
    mat4x4_mult(FP, FT, FPFT);

    /* Qを加算（対角のみ） */
    ekf->P[0][0] = FPFT[0][0] + ekf->Q_roll;
    ekf->P[1][1] = FPFT[1][1] + ekf->Q_pitch;
    ekf->P[2][2] = FPFT[2][2] + ekf->Q_roll_bias;
    ekf->P[3][3] = FPFT[3][3] + ekf->Q_pitch_bias;

    /* 非対角成分 */
    for (int i = 0; i < EKF_STATE_DIM; i++) {
        for (int j = 0; j < EKF_STATE_DIM; j++) {
            if (i != j) {
                ekf->P[i][j] = FPFT[i][j];
            }
        }
    }

    /* 角度のラップ（-π〜π） */
    while (ekf->roll > M_PI) ekf->roll -= 2.0 * M_PI;
    while (ekf->roll < -M_PI) ekf->roll += 2.0 * M_PI;
    while (ekf->pitch > M_PI) ekf->pitch -= 2.0 * M_PI;
    while (ekf->pitch < -M_PI) ekf->pitch += 2.0 * M_PI;
}

/* ============================================================================
 * EKF更新ステップ（加速度計入力）
 * ============================================================================ */

void ekf_update(EKF_IMU *ekf, double ax, double ay, double az) {
    if (!ekf->initialized) return;

    double roll = ekf->roll;
    double pitch = ekf->pitch;

    /* ---- 1. 観測予測 h(x) ---- */
    /* ボディ座標系での重力方向ベクトル */
    double h[3];
    h[0] = -sin(pitch);
    h[1] = sin(roll) * cos(pitch);
    h[2] = cos(roll) * cos(pitch);

    /* ---- 2. 観測値の正規化 z = [ax, ay, az] / ||a|| ---- */
    double norm = sqrt(ax*ax + ay*ay + az*az);
    if (norm < 1e-6) return;  /* ゼロ除算防止 */

    double z[3];
    z[0] = ax / norm;
    z[1] = ay / norm;
    z[2] = az / norm;

    /* ---- 3. イノベーション y = z - h(x) ---- */
    double y[3];
    y[0] = z[0] - h[0];
    y[1] = z[1] - h[1];
    y[2] = z[2] - h[2];

    /* ---- 4. 観測ヤコビアン H = dh/dx ---- */
    /*
     * h = [ -sin(p),
     *        sin(r)*cos(p),
     *        cos(r)*cos(p) ]
     *
     * dh/dr = [ 0,
     *           cos(r)*cos(p),
     *          -sin(r)*cos(p) ]
     *
     * dh/dp = [ -cos(p),
     *          -sin(r)*sin(p),
     *          -cos(r)*sin(p) ]
     *
     * dh/dbias = [0, 0]^T
     *
     * H = [dh/dr, dh/dp, dh/dr_bias, dh/dp_bias]
     *     = [[0,             -cos(p),           0, 0],
     *        [cos(r)*cos(p), -sin(r)*sin(p),   0, 0],
     *        [-sin(r)*cos(p),-cos(r)*sin(p),   0, 0]]
     */
    double H[3][4];
    double cr = cos(roll), sr = sin(roll);
    double cp = cos(pitch), sp = sin(pitch);

    H[0][0] = 0.0;         H[0][1] = -cp;          H[0][2] = 0.0;  H[0][3] = 0.0;
    H[1][0] = cr * cp;     H[1][1] = -sr * sp;     H[1][2] = 0.0;  H[1][3] = 0.0;
    H[2][0] = -sr * cp;    H[2][1] = -cr * sp;     H[2][2] = 0.0;  H[2][3] = 0.0;

    /* ---- 5. S = H * P * H^T + R ---- */
    double PHt[4][3];
    /* P * H^T: P[4x4] * H^T[4x3] = PHt[4x3] */
    for (int i = 0; i < 4; i++) {
        for (int j = 0; j < 3; j++) {
            PHt[i][j] = 0.0;
            for (int k = 0; k < 4; k++) {
                PHt[i][j] += ekf->P[i][k] * H[j][k];  /* H^T[j][k] = H[k][j] */
            }
        }
    }

    double S[3][3];
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            S[i][j] = 0.0;
            for (int k = 0; k < 4; k++) {
                S[i][j] += H[i][k] * PHt[k][j];
            }
            if (i == j) {
                S[i][j] += ekf->R_accel;
            }
        }
    }

    /* ---- 6. Sの逆行列 ---- */
    double Sinv[3][3];
    if (mat3x3_inv(S, Sinv) < 0) {
        fprintf(stderr, "ekf_update: S matrix is singular, skipping update\n");
        return;
    }

    /* ---- 7. カルマンゲイン K = P * H^T * S^-1 = PHt * Sinv ---- */
    double K[4][3];
    for (int i = 0; i < 4; i++) {
        for (int j = 0; j < 3; j++) {
            K[i][j] = 0.0;
            for (int k = 0; k < 3; k++) {
                K[i][j] += PHt[i][k] * Sinv[k][j];
            }
        }
    }

    /* ---- 8. 状態更新 x = x + K * y ---- */
    double Ky[4];
    mat4x3_vec3_mult(K, y, Ky);

    ekf->roll += Ky[0];
    ekf->pitch += Ky[1];
    ekf->roll_bias += Ky[2];
    ekf->pitch_bias += Ky[3];

    /* ---- 9. 共分散更新 P = (I - K*H) * P ---- */
    double KH[4][4];
    for (int i = 0; i < 4; i++) {
        for (int j = 0; j < 4; j++) {
            KH[i][j] = 0.0;
            for (int k = 0; k < 3; k++) {
                KH[i][j] += K[i][k] * H[k][j];
            }
        }
    }

    double I_KH[4][4];
    mat4x4_eye(I_KH);
    for (int i = 0; i < 4; i++) {
        for (int j = 0; j < 4; j++) {
            I_KH[i][j] -= KH[i][j];
        }
    }

    double newP[4][4];
    mat4x4_mult(I_KH, ekf->P, newP);
    memcpy(ekf->P, newP, sizeof(double) * 16);

    /* 角度のラップ */
    while (ekf->roll > M_PI) ekf->roll -= 2.0 * M_PI;
    while (ekf->roll < -M_PI) ekf->roll += 2.0 * M_PI;
    while (ekf->pitch > M_PI) ekf->pitch -= 2.0 * M_PI;
    while (ekf->pitch < -M_PI) ekf->pitch += 2.0 * M_PI;
}

/* ============================================================================
 * 安全な更新（加速度ノルムチェック付き）
 * ============================================================================ */

bool ekf_update_safe(EKF_IMU *ekf, double ax, double ay, double az, double threshold) {
    /* 加速度ノルムを計算 */
    double norm = sqrt(ax*ax + ay*ay + az*az);

    /* 1g = 9.80665 m/s^2。生データがg単位の場合は norm ≈ 1.0 */
    /* 生データがm/s^2の場合は norm ≈ 9.80665 */
    /* thresholdはg単位で指定されることを想定 */

    double g_ref = (norm > 5.0) ? 9.80665 : 1.0;  /* 自動判定 */
    double deviation = fabs(norm - g_ref) / g_ref;

    if (deviation > threshold) {
        /* 動的加速度検出: 更新をスキップ */
        return false;
    }

    ekf_update(ekf, ax, ay, az);
    return true;
}

/* ============================================================================
 * 角度・バイアス取得
 * ============================================================================ */

void ekf_get_angles_deg(const EKF_IMU *ekf, double *roll_deg, double *pitch_deg) {
    if (roll_deg) *roll_deg = ekf->roll * RAD2DEG;
    if (pitch_deg) *pitch_deg = ekf->pitch * RAD2DEG;
}

void ekf_get_bias_dps(const EKF_IMU *ekf, double *roll_bias_dps, double *pitch_bias_dps) {
    if (roll_bias_dps) *roll_bias_dps = ekf->roll_bias * RAD2DEG;
    if (pitch_bias_dps) *pitch_bias_dps = ekf->pitch_bias * RAD2DEG;
}

/* ============================================================================
 * EKFリセット
 * ============================================================================ */

void ekf_reset(EKF_IMU *ekf) {
    ekf->roll = 0.0;
    ekf->pitch = 0.0;
    ekf->roll_bias = 0.0;
    ekf->pitch_bias = 0.0;

    for (int i = 0; i < EKF_STATE_DIM; i++) {
        for (int j = 0; j < EKF_STATE_DIM; j++) {
            ekf->P[i][j] = 0.0;
        }
    }
    ekf->P[0][0] = 1.0;
    ekf->P[1][1] = 1.0;
    ekf->P[2][2] = 0.1;
    ekf->P[3][3] = 0.1;
}
