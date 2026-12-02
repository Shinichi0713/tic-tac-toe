/**
 * @file imu_bno055.h
 * @brief BNO055 IMU読み取り（I2C）ヘッダ
 *
 * BNO055: 9軸絶対方向センサ（加速度・ジャイロ・地磁気）
 * I2Cアドレス: 0x28（ADR=LOW）または 0x29（ADR=HIGH）
 *
 * 使用レジスタ:
 *   OPR_MODE (0x3D): 動作モード設定
 *   EUL_HEADING_LSB (0x1E): オイラー角 Heading
 *   EUL_ROLL_LSB  (0x1C): オイラー角 Roll
 *   EUL_PITCH_LSB (0x1E+2=0x20ではなく、BNO055のEULデータは0x1Aから)
 *
 * BNO055 EULデータマップ:
 *   0x1A: EUL_HEADING_LSB
 *   0x1B: EUL_HEADING_MSB
 *   0x1C: EUL_ROLL_LSB
 *   0x1D: EUL_ROLL_MSB
 *   0x1E: EUL_PITCH_LSB
 *   0x1F: EUL_PITCH_MSB
 *
 * 1 LSB = 1/16 degree
 */

#ifndef IMU_BNO055_H
#define IMU_BNO055_H

#include <stdbool.h>

typedef struct {
    int fd;               /* I2Cファイルディスクリプタ */
    double pitch_deg;     /* ピッチ角 (deg) */
    double roll_deg;      /* ロール角 (deg) */
    double heading_deg;   /* 方位角 (deg) */
    bool initialized;
} IMUHandle;

/**
 * @brief IMU初期化
 * @param imu      IMUハンドル
 * @param i2c_dev  I2Cデバイスパス（例: "/dev/i2c-1"）
 * @param addr     I2Cスレーブアドレス（0x28 または 0x29）
 * @return 0=成功, -1=失敗
 */
int imu_init(IMUHandle *imu, const char *i2c_dev, int addr);

/**
 * @brief IMUから傾きを読み取る
 * @param imu  IMUハンドル（pitch_deg, roll_deg を更新）
 * @return 0=成功, -1=失敗
 */
int imu_read(IMUHandle *imu);

/**
 * @brief IMU終了処理
 * @param imu  IMUハンドル
 */
void imu_close(IMUHandle *imu);

#endif
