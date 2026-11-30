/**
 * @file pulse_detector.h
 * @brief パルス検出動作シミュレータ（C言語版）
 * 
 * 差動レシーバ(AM26LS32相当) → シュミットトリガ → エッジ検出 → パルス形態解釈
 * SMC LECSA/LECSB/LECPA サーボドライバのパルス入力部をモデル化
 */

#ifndef PULSE_DETECTOR_H
#define PULSE_DETECTOR_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * 定数定義
 * ============================================================================ */

/** AM26LS32 差動レシーバ閾値 */
#define DIFF_VTH_P       (0.2)   /* 正閾値 (V) */
#define DIFF_VTH_N       (-0.2)  /* 負閾値 (V) */
#define DIFF_VICM_MAX    (7.0)   /* 同相入力範囲 (V) */

/** シュミットトリガ閾値 */
#define SCHMITT_VT_PLUS  (1.7)   /* 立ち上がり閾値 (V) */
#define SCHMITT_VT_MINUS (1.3)   /* 立ち下がり閾値 (V) */

/** 差動出力 High/Low 電圧（AM26LS31相当） */
#define DRIVER_VOH       (3.3)   /* High出力 (V) */
#define DRIVER_VOL       (0.0)   /* Low出力 (V) */

/** 履歴バッファ最大サイズ */
#define HISTORY_MAX      (4096)
#define EVENTS_MAX       (1024)

/* ============================================================================
 * データ型定義
 * ============================================================================ */

/** パルス入力形態（SMC PA13設定に対応） */
typedef enum {
    PULSE_MODE_CW_CCW    = 0,  /**< 2パルス方式: 正転パルス(PP) / 逆転パルス(NP) */
    PULSE_MODE_PULSE_DIR = 1,  /**< 1パルス方式: パルス列(CLK) / 方向(DIR) */
    PULSE_MODE_AB_PHASE  = 2   /**< A相/B相方式: クワドラチャーエンコーダ */
} PulseMode;

/** エッジ種別 */
typedef enum {
    EDGE_NONE    = 0,
    EDGE_RISING  = 1,
    EDGE_FALLING = 2
} EdgeType;

/** 差動信号の1サンプル */
typedef struct {
    double t;    /**< 時刻 (s) */
    double vp;   /**< +端子電圧 (V) */
    double vm;   /**< -端子電圧 (V) */
} DifferentialSample;

/** 差動レシーバ履歴 */
typedef struct {
    double t[HISTORY_MAX];
    double vod[HISTORY_MAX];
    double vicm[HISTORY_MAX];
    size_t count;
} DiffHistory;

/** シュミットトリガ履歴 */
typedef struct {
    double t[HISTORY_MAX];
    bool state[HISTORY_MAX];
    size_t count;
} SchmittHistory;

/** エッジ検出履歴 */
typedef struct {
    double t[EVENTS_MAX];
    EdgeType edge[EVENTS_MAX];
    size_t count;
} EdgeHistory;

/** パルスイベント */
typedef struct {
    double t;          /**< 発生時刻 (s) */
    const char *axis;  /**< "PP", "NP", "CLK", "A" など */
    int direction;     /**< +1: 正転/CW, -1: 逆転/CCW */
} PulseEvent;

/** パルスイベント履歴 */
typedef struct {
    PulseEvent events[EVENTS_MAX];
    size_t count;
} EventHistory;

/* ============================================================================
 * モジュール構造体
 * ============================================================================ */

/** 差動レシーバ（AM26LS32当） */
typedef struct {
    double vth_p;      /**< 正閾値 (V) */
    double vth_n;      /**< 負閾値 (V) */
    double vicm_max;   /**< 同相入力範囲 (V) */
    DiffHistory history;
} DifferentialReceiver;

/** シュミットトリガ入力バッファ */
typedef struct {
    double v_t_plus;   /**< 立ち上がり閾値 (V) */
    double v_t_minus;  /**< 立ち下がり閾値 (V) */
    bool state;        /**< 現在状態 */
    SchmittHistory history;
} SchmittTrigger;

/** エッジ検出回路 */
typedef struct {
    bool prev_state;   /**< 前回状態 */
    EdgeHistory history;
} EdgeDetector;

/** パルス形態解釈回路 */
typedef struct {
    PulseMode mode;    /**< パルス形態設定 */
    bool pp_prev;      /**< PP前回状態 */
    bool np_prev;      /**< NP前回状態 */
    bool dir_state;    /**< DIR信号状態（1パルス方式） */
    EventHistory history;
} PulseInterpreter;

/** パルス検出器全体（4段構成） */
typedef struct {
    DifferentialReceiver diff_pp;
    DifferentialReceiver diff_np;
    SchmittTrigger schmitt_pp;
    SchmittTrigger schmitt_np;
    EdgeDetector edge_pp;
    EdgeDetector edge_np;
    PulseInterpreter interpreter;
} PulseDetector;

/* ============================================================================
 * 関数プロトタイプ
 * ============================================================================ */

/* 初期化関数 */
void diff_receiver_init(DifferentialReceiver *rx, double vth_p, double vth_n, double vicm_max);
void schmitt_init(SchmittTrigger *st, double v_t_plus, double v_t_minus);
void edge_detector_init(EdgeDetector *ed);
void pulse_interpreter_init(PulseInterpreter *pi, PulseMode mode);
void pulse_detector_init(PulseDetector *pd, PulseMode mode);

/* 処理関数 */
bool diff_receiver_process(DifferentialReceiver *rx, const DifferentialSample *sample);
bool schmitt_process(SchmittTrigger *st, double t, bool voltage);
EdgeType edge_detector_process(EdgeDetector *ed, double t, bool state);
void pulse_interpreter_process(PulseInterpreter *pi, double t, bool pp_state, bool np_state);
void pulse_detector_feed(PulseDetector *pd, const DifferentialSample *pp, const DifferentialSample *np);

/* 波形生成関数 */
int generate_differential_pulse(
    DifferentialSample *out, int max_samples,
    double freq, double duration, double rise_fall_time,
    double noise_amp, double common_noise_amp, double sample_rate, unsigned int seed
);
void shift_waveform(DifferentialSample *dst, const DifferentialSample *src, int count, double shift_ratio);

/* ユーティリティ */
void print_summary(const PulseDetector *pd);

#ifdef __cplusplus
}
#endif

#endif /* PULSE_DETECTOR_H */
