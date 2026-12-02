/**
 * @file pulse_output.c
 * @brief pigpioによる4chパルス出力実装
 *
 * pigpioライブラリを使用してGPIOからパルス列を出力します。
 * コンパイル時に -lpigpio -lrt -lpthread が必要
 */

#include "pulse_output.h"
#include <stdio.h>
#include <pigpio.h>
#include <unistd.h>

int pulse_init(PulseOutputHandle *handle, const PulseChannelConfig cfg[NUM_PULSE_CHANNELS]) {
    if (gpioInitialise() < 0) {
        fprintf(stderr, "pulse_init: pigpio initialization failed\n");
        return -1;
    }

    for (int i = 0; i < NUM_PULSE_CHANNELS; i++) {
        handle->config[i] = cfg[i];
        gpioSetMode(cfg[i].gpio_pp, PI_OUTPUT);
        gpioSetMode(cfg[i].gpio_dir, PI_OUTPUT);
        gpioWrite(cfg[i].gpio_pp, 0);
        gpioWrite(cfg[i].gpio_dir, 0);
    }

    handle->initialized = true;
    printf("Pulse output initialized: %d channels\n", NUM_PULSE_CHANNELS);
    for (int i = 0; i < NUM_PULSE_CHANNELS; i++) {
        printf("  CH%d: PP=GPIO%d, DIR=GPIO%d\n",
               i, cfg[i].gpio_pp, cfg[i].gpio_dir);
    }
    return 0;
}

int pulse_send(PulseOutputHandle *handle, int axis, int pulses, unsigned int pulse_interval_us) {
    if (!handle->initialized || axis < 0 || axis >= NUM_PULSE_CHANNELS) return -1;

    int pp_gpio = handle->config[axis].gpio_pp;
    int dir_gpio = handle->config[axis].gpio_dir;

    bool dir = (pulses >= 0);
    int n = abs(pulses);

    gpioWrite(dir_gpio, dir ? 1 : 0);
    usleep(5);  /* 方向確立待ち 5μs */

    for (int i = 0; i < n; i++) {
        gpioWrite(pp_gpio, 1);
        gpioDelay(pulse_interval_us / 2);
        gpioWrite(pp_gpio, 0);
        gpioDelay(pulse_interval_us / 2);
    }

    return 0;
}

int pulse_send_all(PulseOutputHandle *handle, const int pulses[NUM_PULSE_CHANNELS],
                   unsigned int pulse_interval_us) {
    if (!handle->initialized) return -1;

    /* 方向設定 */
    for (int i = 0; i < NUM_PULSE_CHANNELS; i++) {
        gpioWrite(handle->config[i].gpio_dir, (pulses[i] >= 0) ? 1 : 0);
    }
    usleep(5);

    /* 各軸の最大パルス数を求める */
    int max_pulses = 0;
    for (int i = 0; i < NUM_PULSE_CHANNELS; i++) {
        int n = abs(pulses[i]);
        if (n > max_pulses) max_pulses = n;
    }

    /* 各パルスステップで、パルスが必要な軸を同時に出力 */
    for (int step = 0; step < max_pulses; step++) {
        uint32_t set_mask = 0;
        uint32_t clr_mask = 0;

        for (int i = 0; i < NUM_PULSE_CHANNELS; i++) {
            int n = abs(pulses[i]);
            if (step < n) {
                set_mask |= (1u << handle->config[i].gpio_pp);
            }
        }

        /* 同時に立ち上げ */
        gpioWaveAddSerial(set_mask, pulse_interval_us / 2, 1, 0, NULL);
        /* 簡易版: 個別に出力 */
        for (int i = 0; i < NUM_PULSE_CHANNELS; i++) {
            int n = abs(pulses[i]);
            if (step < n) {
                gpioWrite(handle->config[i].gpio_pp, 1);
            }
        }
        gpioDelay(pulse_interval_us / 2);

        /* 同時に立下げ */
        for (int i = 0; i < NUM_PULSE_CHANNELS; i++) {
            gpioWrite(handle->config[i].gpio_pp, 0);
        }
        gpioDelay(pulse_interval_us / 2);
    }

    return 0;
}

void pulse_close(PulseOutputHandle *handle) {
    if (handle->initialized) {
        for (int i = 0; i < NUM_PULSE_CHANNELS; i++) {
            gpioWrite(handle->config[i].gpio_pp, 0);
            gpioWrite(handle->config[i].gpio_dir, 0);
        }
        gpioTerminate();
        handle->initialized = false;
    }
}
