/**
 * @file main.c
 * @brief パルス検出 → ステッピングモータ駆動 統合デモ
 * 
 * ePI-09相当のパルス列を生成し、パルス検出器で解析後、
 * 検出イベントをステッピングモータに供給して駆動をシミュレートする。
 * 
 * コンパイル:
 *   gcc -o pulse_stepper_demo main.c pulse_detector.c stepper_motor.c -lm
 * 実行:
 *   ./pulse_stepper_demo
 */

#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include "pulse_detector.h"
#include "stepper_motor.h"

/* シミュレーションパラメータ */
#define PULSE_FREQ_HZ       (1000000.0)   /* 1MHz（SMC LECSA差動入力上限） */
#define SIM_DURATION_S      (1.0e-3)       /* 1ms（1000パルス分） */
#define SAMPLE_RATE_HZ      (100000000.0) /* 100MHzサンプリング */
#define MAX_SAMPLES         (102400)       /* 100MHz × 1.024ms */

int main(void) {
    printf("======================================================================\n");
    printf("パル検出 → ステッピングモータ駆動 統合デモ（C言語版）\n");
    printf("======================================================================\n");

    /* === パラメータ表示 === */
    printf("\n【シミュレーション条件】\n");
    printf("  パルス周波数: %.1f MHz\n", PULSE_FREQ_HZ / 1e6);
    printf("  シミュレーション時間: %.1f ms\n", SIM_DURATION_S * 1e3);
    printf("  サンプリングレート: %.0f MHz\n", SAMPLE_RATE_HZ / 1e6);
    printf("  期待パルス数: %.0f パルス\n", PULSE_FREQ_HZ * SIM_DURATION_S);

    /* === 波形生成 === */
    DifferentialSample *pp_wave = malloc(MAX_SAMPLES * sizeof(DifferentialSample));
    DifferentialSample *np_wave = malloc(MAX_SAMPLES * sizeof(DifferentialSample));
    if (!pp_wave || !np_wave) {
        fprintf(stderr, "メモリ確保失敗\n");
        return 1;
    }

    int count = generate_differential_pulse(
        pp_wave, MAX_SAMPLES,
        PULSE_FREQ_HZ, SIM_DURATION_S, 20e-9,  /* 20ns立ちがり時間 */
        0.05, 0.5,                              /* ノイズ */
        SAMPLE_RATE_HZ, 42
    );
    shift_waveform(np_wave, pp_wave, count, 0.25);  /* NPを1/4周期ずらし */

    printf("  生成サンプル数: %d\n", count);

    /* === パルス検出器で処理 === */
    PulseDetector detector;
    pulse_detector_init(&detector, PULSE_MODE_CW_CCW);

    for (int i = 0; i < count; i++) {
        pulse_detector_feed(&detector, &pp_wave[i], &np_wave[i]);
    }

    printf("\n【パルス検出結果】\n");
    printf("  検出イベント数: %zu\n", detector.interpreter.history.count);
    printf("  最初の10イベント:\n");
    for (size_t i = 0; i < 10 && i < detector.interpreter.history.count; i++) {
        PulseEvent *ev = &detector.interpreter.history.events[i];
        printf("    t=%6.2fμs | %s | %s\n",
               ev->t * 1e6, ev->axis,
               ev->direction > 0 ? "正転(CW)" : "逆転(CCW)");
    }

    /* === ステッピングモータ駆動 === */
    printf("\n======================================================================\n");
    printf("【ステッピングモータ駆動シミュレーション】\n");
    printf("======================================================================\n");

    /* モータ1: フルステップ */
    StepperMotor motor_full;
    stepper_init(&motor_full, STEPPER_MODE_FULLSTEP);
    stepper_set_current_limit(&motor_full, 1.0, 0.1);  /* VREF=1.0V, RS=0.1Ω */

    /* モータ2: ハーフステップ */
    StepperMotor motor_half;
    stepper_init(&motor_half, STEPPER_MODE_HALFSTEP);
    stepper_set_current_limit(&motor_half, 1.0, 0.1);

    /* 通電パターンテーブル表示 */
    stepper_print_coil_table();

    /* パルスイベントをモータに供給（最初の20イベントだけ表示） */
    printf("\n【フルステップモータ駆動（最初の20ステップ）】\n");
    printf("  初期状態:\n");
    stepper_print_state(&motor_full);

    int display_limit = 20;
    int pulse_applied = 0;
    for (size_t i = 0; i < detector.interpreter.history.count; i++) {
        PulseEvent *ev = &detector.interpreter.history.events[i];

        /* 正転イベントのみをフルステップモータに供給 */
        if (ev->direction > 0) {
            stepper_process_pulse(&motor_full, ev);
            pulse_applied++;

            if (pulse_applied <= display_limit) {
                printf("\n  パルス[%d] t=%.2fμs:\n", pulse_applied, ev->t * 1e6);
                stepper_print_state(&motor_full);
            }
        }

        /* 全イベントをハーフステップモータに供給 */
        stepper_process_pulse(&motor_half, ev);

        if (pulse_applied >= 100) break;  /* 100パルスで停止 */
    }

    /* 最終状態 */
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
           (1e6 / 200.0) * 60.0);  /* 1MHz / 200step × 60s */

    printf("\n【ハーフステップモータ】\n");
    printf("  供給イベント数: %zu\n", detector.interpreter.history.count);
    stepper_print_state(&motor_half);
    printf("  回転速度: %.2f rpm（理論値: %.2f rpm @1MHz）\n",
           stepper_get_speed_rpm(&motor_half, sim_time),
           (1e6 / 400.0) * 60.0);  /* 1MHz / 400step × 60s */

    /* 電流チョッピングの効果確認 */
    printf("\n【電流チョッピング確認】\n");
    StepperMotor motor_chop;
    stepper_init(&motor_chop, STEPPER_MODE_FULLSTEP);
    stepper_set_current_limit(&motor_chop, 0.5, 0.1);  /* 電流制限を0.5Aに */

    /* 強制的に電流を超過させてチョッピングを確認 */
    motor_chop.coil_current_a = 300;  /* 255を超える異常値 */
    motor_chop.coil_current_b = -300;
    printf("  チョッピング前: A=%+4d, B=%+4d\n", motor_chop.coil_current_a, motor_chop.coil_current_b);
    stepper_chop_current(&motor_chop);
    printf("  チョッピング後: A=%+4d, B=%+4d（制限値にクリップ）\n", 
           motor_chop.coil_current_a, motor_chop.coil_current_b);

    /* クリーンアップ */
    free(pp_wave);
    free(np_wave);

    printf("\n======================================================================\n");
    printf("シミュレーション完\n");
    printf("======================================================================\n");

    return 0;
}
