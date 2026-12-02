/**
 * @file pulse_output.h
 * @brief pigpioによる4chパルス出力ヘッダ
 *
 * pigpioライブラリを使用してGPIOからパルス列を出力します。
 * 各軸: PP（パルスプラス）とDIR（方向）の2信号
 *
 * pigpioのインストール:
 *   sudo apt-get install pigpio libpigpio-dev
 * デーモン起動:
 *   sudo pigpiod
 *
 * pigpioのwave_chainを使うことで、4ch同時にμs精度で
 * パルスを出力できます。ここでは簡易版として、各軸を順次
 * 出力する方式を実装しています。
 */

#ifndef PULSE_OUTPUT_H
#define PULSE_OUTPUT_H

#include <stdbool.h>
#include <stdint.h>

#define NUM_PULSE_CHANNELS  4

/* シリンダ配置 */
typedef enum {
    CH_FL = 0,
    CH_FR = 1,
    CH_RL = 2,
    CH_RR = 3
} PulseChannelID;

/* パルスチャンネル設定 */
typedef struct {
    int gpio_pp;    /* パルス出力GPIO */
    int gpio_dir;   /* 方向出力GPIO */
} PulseChannelConfig;

typedef struct {
    PulseChannelConfig config[NUM_PULSE_CHANNELS];
    bool initialized;
} PulseOutputHandle;

/**
 * @brief パルス出初期化
 * @param handle   パルス出力ハンドル
 * @param cfg      各軸のGPIO設定配列（要素数NUM_PULSE_CHANNELS）
 * @return 0=成功, -1=失敗
 */
int pulse_init(PulseOutputHandle *handle, const PulseChannelConfig cfg[NUM_PULSE_CHANNELS]);

/**
 * @brief 指定パルス数を出力
 * @param handle  パルス出力ハンドル
 * @param axis    軸インデックス（0〜3）
 * @param pulses  パルス数（正=UP, 負=DOWN）
 * @param pulse_interval_us  パルス間隔（μs）
 * @return 0=成功, -1=失敗
 *
 * 注意: この関数はブロッキングです。パルス出力完了まで戻りません。
 * 制御周期内に収まるよう、pulse_interval_us を調整してください。
 */
int pulse_send(PulseOutputHandle *handle, int axis, int pulses, unsigned int pulse_interval_us);

/**
 * @brief 全軸に同時にパルスを出力（簡易版: 順次出力）
 * @param handle  パルス出力ハンドル
 * @param pulses  各軸のパルス数配列（正=UP, 負=DOWN）
 * @param pulse_interval_us  パルス間隔（μs）
 * @return 0=成功, -1=失敗
 */
int pulse_send_all(PulseOutputHandle *handle, const int pulses[NUM_PULSE_CHANNELS],
                   unsigned int pulse_interval_us);

/**
 * @brief パルス出力終了処理
 * @param handle  パルス出力ハンドル
 */
void pulse_close(PulseOutputHandle *handle);

#endif
