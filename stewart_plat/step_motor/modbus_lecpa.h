/**
 * @file modbus_lecpa.h
 * @brief LECPAN1 Modbus通信（RS485）ヘッダ
 *
 * 使用レジスタ（SMC LECPA通信仕様）:
 *   D9000〜D9001: 現在位置（2レジスタ、32bit符号付き）
 *   D9002:        現在速度（mm/s）
 *   D9004〜D9005: 目標位置
 *   D9006:        実行中ステップデータNo.
 *
 * コンパイル時に -lmodbus が必要
 */

#ifndef MODBUS_LECPA_H
#define MODBUS_LECPA_H

#include <modbus/modbus.h>
#include <stdbool.h>

#define NUM_AXES  4

/* LECPAN1 Modbusレジスタアドレス */
#define REG_CURRENT_POS_LO  9000
#define REG_CURRENT_POS_HI  9001
#define REG_CURRENT_SPEED   9002
#define REG_TARGET_POS_LO   9004
#define REG_TARGET_POS_HI   9005
#define REG_STEP_NO         9006

typedef struct {
    modbus_t *ctx;              /* Modbusコンテキスト */
    int slave_ids[NUM_AXES];    /* 各軸のModbusスレーブID */
    bool connected;
} ModbusHandle;

/**
 * @brief Modbus初期化
 * @param handle   Modbusハンドル
 * @param port     シリアルポート（例: "/dev/ttyUSB0"）
 * @param baud     ボーレート（LECPAN1デフォルト: 38400）
 * @param ids      各軸のスレーブID配列（要素数NUM_AXES）
 * @return 0=成功, -1=失敗
 */
int modbus_init(ModbusHandle *handle, const char *port, int baud, const int ids[NUM_AXES]);

/**
 * @brief 1軸の現在位置を読み出す
 * @param handle  Modbusハンドル
 * @param axis    軸インデックス（0〜3）
 * @param pos     現在位置出力（エンコーダカウント値）
 * @return 0=成功, -1=失敗
 */
int modbus_read_position(ModbusHandle *handle, int axis, int32_t *pos);

/**
 * @brief 全軸の現在位置を一括読み出し
 * @param handle  Modbusハンドル
 * @param pos     位置配列（要素数NUM_AXES、出力）
 * @return 0=成功, -1=失敗
 */
int modbus_read_all_positions(ModbusHandle *handle, int32_t pos[NUM_AXES]);

/**
 * @brief Modbus終了処理
 * @param handle  Modbusハンドル
 */
void modbus_close(ModbusHandle *handle);

#endif
