/**
 * @file pulse_detector.c
 * @brief パルス検出動作シミュレータ（C言語版実装）
 */

#include "pulse_detector.h"
#include <stdio.h>
#include <stdlib.h>
#include <math.h>

/* ============================================================================
 * 乱数生成（簡易 xorshift）
 * ============================================================================ */
static uint32_t xorshift_seed = 1;

static void xorshift_srand(unsigned int seed) {
    xorshift_seed = (seed == 0) ? 1 : seed;
}

static uint32_t xorshift_rand(void) {
    xorshift_seed ^= xorshift_seed << 13;
    xorshift_seed ^= xorshift_seed >> 17;
    xorshift_seed ^= xorshift_seed << 5;
    return xorshift_seed;
}

static double random_uniform(double min, double max) {
    return min + (max - min) * ((double)xorshift_rand() / 4294967295.0);
}

/* ============================================================================
 * 差動レシーバ（AM26LS32相当）
 * ============================================================================ */

void diff_receiver_init(DifferentialReceiver *rx, double vth_p, double vth_n, double vicm_max) {
    rx->vth_p = vth_p;
    rx->vth_n = vth_n;
    rx->vicm_max = vicm_max;
    rx->history.count = 0;
}

/**
 * @brief 差動レシーバ処理
 * 
 * 差動電圧 VOD = VP - VM を計算し、閾値と比較してHigh/Lowを判定する。
 * 同相電圧 VICM = (VP + VM) / 2 が ±vicm_max 以内であればノイズを除去できる。
 * 
 * @param rx   差動レシーバ構造体
 * @param sample 入力サンプル
 * @return true: High, false: Low, （戻り値を使わない場合は不確定を表現できないので、
 *         本実装では不確定時に前状態を維持する設計とする）
 */
bool diff_receiver_process(DifferentialReceiver *rx, const DifferentialSample *sample) {
    double vod = sample->vp - sample->vm;           /* 差動電圧 */
    double vicm = (sample->vp + sample->vm) / 2.0;  /* 同相電圧 */

    size_t idx = rx->history.count;
    if (idx < HISTORY_MAX) {
        rx->history.t[idx] = sample->t;
        rx->history.vod[idx] = vod;
        rx->history.vicm[idx] = vicm;
        rx->history.count++;
    }

    /* 同相範囲チェック: ±7Vを超えると動作保証外 */
    if (fabs(vicm) > rx->vicm_max) {
        /* 異常: 不確定領域として扱う（ここでは前状態維持を呼び出し側で行う） */
        return false; /* 簡易的にLowを返す。実際にはエラーフラグを立てる */
    }

    /* 差動閾値判定 */
    if (vod > rx->vth_p) {
        return true;   /* Highレル */
    } else if (vod < rx->vth_n) {
        return false;  /* Lowレベル */
    } else {
        /* 不確定領域 (-0.2V ~ +0.2V): 前状態維持 */
        /* 簡易実装: 0に近い場合はLow、境界付近は前の状態を保持する必要があるが、
           ここでは履歴の最後の状態を参照できないため、呼び出し側で対応 */
        return (vod >= 0.0);
    }
}

/* ============================================================================
 * シュミットトリガ入力バッファ
 * ============================================================================ */

void schmitt_init(SchmittTrigger *st, double v_t_plus, double v_t_minus) {
    st->v_t_plus = v_t_plus;
    st->v_t_minus = v_t_minus;
    st->state = false;
    st->history.count = 0;
}

/**
 * @brief シュミットトリガ処理
 * 
 * 立ち上がり閾値 V_T+ と立ち下がり閾値 V_T- のヒステリシス特性により、
 * ノイズによるチャタリングを防止する。
 * 
 * @param st      シュミットトリガ構造体
 * @param t       時刻 (s)
 * @param voltage 差動レシーバ出力（true=High, false=Low）
 * @return 現在のデジタル状態
 */
bool schmitt_process(SchmittTrigger *st, double t, bool voltage) {
    double v = voltage ? DRIVER_VOH : DRIVER_VOL;  /* 単端電圧換算 */

    /* ヒステリシス判定 */
    if (v > st->v_t_plus && !st->state) {
        st->state = true;
    } else if (v < st->v_t_minus && st->state) {
        st->state = false;
    }
    /* 閾値間 (1.3V ~ 1.7V) は状態を維持 */

    size_t idx = st->history.count;
    if (idx < HISTORY_MAX) {
        st->history.t[idx] = t;
        st->history.state[idx] = st->state;
        st->history.count++;
    }

    return st->state;
}

/* ============================================================================
 * エッジ検出回路
 * ============================================================================ */

void edge_detector_init(EdgeDetector *ed) {
    ed->prev_state = false;
    ed->history.count = 0;
}

/**
 * @brief エッジ検出処理
 * 
 * 前回状態と現在状態の比較により、立ち上がり/立ち下がりエッジを検出する。
 * SMCドライバは立ち上がりエッジで1カウントする。
 * 
 * @param ed    エッジ検出回路構造体
 * @param t     時刻 (s)
 * @param state 現在のデジタル状態
 * @return 検出されたエッジ種別
 */
EdgeType edge_detector_process(EdgeDetector *ed, double t, bool state) {
    EdgeType edge = EDGE_NONE;

    if (state && !ed->prev_state) {
        edge = EDGE_RISING;
    } else if (!state && ed->prev_state) {
        edge = EDGE_FALLING;
    }

    if (edge != EDGE_NONE) {
        size_t idx = ed->history.count;
        if (idx < EVENTS_MAX) {
            ed->history.t[idx] = t;
            ed->history.edge[idx] = edge;
            ed->history.count++;
        }
    }

    ed->prev_state = state;
    return edge;
}

/* ============================================================================
 * パルス形態解釈回路（PA13設定依存）
 * ============================================================================ */

void pulse_interpreter_init(PulseInterpreter *pi, PulseMode mode) {
    pi->mode = mode;
    pi->pp_prev = false;
    pi->np_prev = false;
    pi->dir_state = false;
    pi->history.count = 0;
}

/**
 * @brief パルス形態解釈処理
 * 
 * PA13パラメータ設定に応じて、PP/NP信号の組み合わせを異なる動作に解釈する。
 * 
 * @param pi       パルス形態解釈回路構造体
 * @param t        時刻 (s)
 * @param pp_state PP端子の現在状態
 * @param np_state NP端子の現在状態
 */
void pulse_interpreter_process(PulseInterpreter *pi, double t, bool pp_state, bool np_state) {
    switch (pi->mode) {
        case PULSE_MODE_CW_CCW:
            /* 2パルス方式: PPの立ち上がり=正転, NPの立ち上がり=逆転 */
            if (pp_state && !pi->pp_prev) {
                size_t idx = pi->history.count;
                if (idx < EVENTS_MAX) {
                    pi->history.events[idx].t = t;
                    pi->history.events[idx].axis = "PP";
                    pi->history.events[idx].direction = +1;
                    pi->history.count++;
                }
            }
            if (np_state && !pi->np_prev) {
                size_t idx = pi->history.count;
                if (idx < EVENTS_MAX) {
                    pi->history.events[idx].t = t;
                    pi->history.events[idx].axis = "NP";
                    pi->history.events[idx].direction = -1;
                    pi->history.count++;
                }
            }
            break;

        case PULSE_MODE_PULSE_DIR:
            /* 1パルス方式: PPの立ち上がりでカウント、NPの状態で方向判定 */
            if (pp_state && !pi->pp_prev) {
                int direction = np_state ? +1 : -1;
                size_t idx = pi->history.count;
                if (idx < EVENTS_MAX) {
                    pi->history.events[idx].t = t;
                    pi->history.events[idx].axis = "CLK";
                    pi->history.events[idx].direction = direction;
                    pi->history.count++;
                }
            }
            pi->dir_state = np_state;
            break;

        case PULSE_MODE_AB_PHASE:
            /* A/B相方式: A相(PP)の立ち上がり時のB相(NP)レベルで方向判定 */
            if (pp_state && !pi->pp_prev) {
                int direction = !np_state ? +1 : -1;
                size_t idx = pi->history.count;
                if (idx < EVENTS_MAX) {
                    pi->history.events[idx].t = t;
                    pi->history.events[idx].axis = "A";
                    pi->history.events[idx].direction = direction;
                    pi->history.count++;
                }
            }
            break;
    }

    pi->pp_prev = pp_state;
    pi->np_prev = np_state;
}

/* ============================================================================
 * パルス検出器全体
 * ============================================================================ */

void pulse_detector_init(PulseDetector *pd, PulseMode mode) {
    diff_receiver_init(&pd->diff_pp, DIFF_VTH_P, DIFF_VTH_N, DIFF_VICM_MAX);
    diff_receiver_init(&pd->diff_np, DIFF_VTH_P, DIFF_VTH_N, DIFF_VICM_MAX);
    schmitt_init(&pd->schmitt_pp, SCHMITT_VT_PLUS, SCHMITT_VT_MINUS);
    schmitt_init(&pd->schmitt_np, SCHMITT_VT_PLUS, SCHMITT_VT_MINUS);
    edge_detector_init(&pd->edge_pp);
    edge_detector_init(&pd->edge_np);
    pulse_interpreter_init(&pd->interpreter, mode);
}

/**
 * @brief パルス検出器にサンプルを供給
 * 
 * ①差動レシーバ → ②シュミットトリガ → ③エッジ検出 → ④パルス形態解釈
 * 
 * @param pd パルス検出器構造体
 * @param pp PP端子サンプル
 * @param np NP端子サンプル
 */
void pulse_detector_feed(PulseDetector *pd, const DifferentialSample *pp, const DifferentialSample *np) {
    /* ① 差動レシーバ: (VP - VM) 電位差を判定 */
    bool raw_pp = diff_receiver_process(&pd->diff_pp, pp);
    bool raw_np = diff_receiver_process(&pd->diff_np, np);

    /* ② シュミットトリガ: ヒステリシスでノイズ除去・整形 */
    bool st_pp = schmitt_process(&pd->schmitt_pp, pp->t, raw_pp);
    bool st_np = schmitt_process(&pd->schmitt_np, np->t, raw_np);

    /* ③ エッジ検出: 立ち上がり/立ち下がりを検出 */
    edge_detector_process(&pd->edge_pp, pp->t, st_pp);
    edge_detector_process(&pd->edge_np, np->t, st_np);

    /* ④ パルス形態解釈: PA13設定に応じて動作に変換 */
    pulse_interpreter_process(&pd->interpreter, pp->t, st_pp, st_np);
}

/* ============================================================================
 * 波形生成
 * ============================================================================ */

/**
 * @brief ePI-09相当の差動パルス波形を生成
 * 
 * @param out              出力バッファ
 * @param max_samples      バッファ最大サイズ
 * @param freq             パルス周波数 (Hz)。SMC LECSA差動入力上限は1MHz。
 * @param duration         波形長 (s)
 * @param rise_fall_time   立ち上がり/立ち下がり時間 (s)。AM26LS31典型値=20ns。
 * @param noise_amp        差動ノイズ振幅 (V)
 * @param common_noise_amp 同相ノイズ振幅 (V)
 * @param sample_rate      サンプリングレート (Hz)。100MHz = 10ns分解能。
 * @param seed             乱数シード
 * @return 生成されたサンプル数
 */
int generate_differential_pulse(
    DifferentialSample *out, int max_samples,
    double freq, double duration, double rise_fall_time,
    double noise_amp, double common_noise_amp, double sample_rate, unsigned int seed
) {
    xorshift_srand(seed);

    double dt = 1.0 / sample_rate;
    double period = 1.0 / freq;
    double tr_norm = rise_fall_time / period;
    int count = (int)(duration * sample_rate);
    if (count > max_samples) count = max_samples;

    for (int i = 0; i < count; i++) {
        double t = i * dt;
        double phase = fmod(t, period) / period;
        double ideal;

        /* 立ち上がり/立ち下がりを考慮した理想波形 */
        if (phase < 0.5 - tr_norm / 2.0) {
            ideal = 1.0;
        } else if (phase < 0.5 + tr_norm / 2.0) {
            ideal = 1.0 - (phase - (0.5 - tr_norm / 2.0)) / tr_norm;
        } else if (phase < 1.0 - tr_norm / 2.0) {
            ideal = 0.0;
        } else {
            ideal = (phase - (1.0 - tr_norm / 2.0)) / tr_norm;
        }

        /* 差動出力: High時は VP=3.3V, VM=0V / Low時は VP=0V, VM=3.3V */
        double vp_ideal = DRIVER_VOH * ideal;
        double vm_ideal = DRIVER_VOH * (1.0 - ideal);

        /* ノイズ付加 */
        double diff_noise = random_uniform(-noise_amp, noise_amp);
        double common_noise = random_uniform(-common_noise_amp, common_noise_amp);

        out[i].t = t;
        out[i].vp = vp_ideal + common_noise + diff_noise / 2.0;
        out[i].vm = vm_ideal + common_noise - diff_noise / 2.0;
    }

    return count;
}

/**
 * @brief 波形を位相ずらし（2パルス方式のNP波形成などに使用）
 * 
 * @param dst         出力バッファ
 * @param src         元波形
 * @param count       サンプル数
 * @param shift_ratio 位相ずらし比率 (0.0 ~ 1.0)。0.25 = 1/4周期ずらし。
 */
void shift_waveform(DifferentialSample *dst, const DifferentialSample *src, int count, double shift_ratio) {
    int shift = (int)(count * shift_ratio) % count;

    for (int i = 0; i < count; i++) {
        int src_idx = (i + shift) % count;
        dst[i].t = src[i].t;
        dst[i].vp = src[src_idx].vp;
        dst[i].vm = src[src_idx].vm;
    }
}

/* ============================================================================
 * ユーティリティ
 * ============================================================================ */

void print_summary(const PulseDetector *pd) {
    printf("======================================================================\n");
    printf("パルス検出動作シミュレーション結果（C言語版）\n");
    printf("======================================================================\n");

    printf("\n【① 差動レシーバ（AM26LS32相当）】\n");
    printf("  正閾値: +%.1fV / 負閾値: %.1fV\n", pd->diff_pp.vth_p, pd->diff_pp.vth_n);
    printf("  同相範囲: ±%.1fV\n", pd->diff_pp.vicm_max);
    printf("  PP端子 差動電圧履歴（最初の10点）:\n");
    for (size_t i = 0; i < 10 && i < pd->diff_pp.history.count; i++) {
        double t = pd->diff_pp.history.t[i];
        double vod = pd->diff_pp.history.vod[i];
        double vicm = pd->diff_pp.history.vicm[i];
        const char *status = (vod > 0.2) ? "High" : ((vod < -0.2) ? "Low" : "?");
        printf("    t=%7.1fns | VOD=%+7.3fV | VICM=%+7.3fV | %s\n", t * 1e9, vod, vicm, status);
    }

    printf("\n【② シュミットトリガ】\n");
    printf("  立ち上がり閾値: %.1fV\n", pd->schmitt_pp.v_t_plus);
    printf("  立ち下がり閾値: %.1fV\n", pd->schmitt_pp.v_t_minus);
    printf("  ヒステリシス幅: %.1fV\n", pd->schmitt_pp.v_t_plus - pd->schmitt_pp.v_t_minus);
    printf("  PP端子 出力履歴（最初の10点）:\n");
    for (size_t i = 0; i < 10 && i < pd->schmitt_pp.history.count; i++) {
        printf("    t=%7.1fns | STATE=%s\n", pd->schmitt_pp.history.t[i] * 1e9,
               pd->schmitt_pp.history.state[i] ? "High" : "Low");
    }

    printf("\n【③ エッジ検出回路】\n");
    printf("  PP端子 検出エッジ数: %zu\n", pd->edge_pp.history.count);
    printf("  NP端子 検出エッジ数: %zu\n", pd->edge_np.history.count);
    printf("  PP端子 立ち上がりエッジ（最初の5点）:\n");
    int printed = 0;
    for (size_t i = 0; i < pd->edge_pp.history.count && printed < 5; i++) {
        if (pd->edge_pp.history.edge[i] == EDGE_RISING) {
            printf("    t=%.2f μs | RISING\n", pd->edge_pp.history.t[i] * 1e6);
            printed++;
        }
    }

    printf("\n【④ パルス形態解釈（PA13=0: 2パルス方式）】\n");
    printf("  検出イベント数: %zu\n", pd->interpreter.history.count);
    printf("  イベント一覧（最初の10件）:\n");
    for (size_t i = 0; i < 10 && i < pd->interpreter.history.count; i++) {
        const PulseEvent *ev = &pd->interpreter.history.events[i];
        const char *dir_str = (ev->direction > 0) ? "正転(CW)" : "逆転(CCW)";
        printf("    t=%6.2f μs | %s | %s\n", ev->t * 1e6, ev->axis, dir_str);
    }

    printf("\n【検証サマリ】\n");
    printf("  サンプル数: PP=%zu, NP=%zu\n", pd->diff_pp.history.count, pd->diff_np.history.count);
    printf("  エッジ検出: PP=%zu, NP=%zu\n", pd->edge_pp.history.count, pd->edge_np.history.count);
    printf("  パルスイベント: %zu 件\n", pd->interpreter.history.count);
}

/* ============================================================================
 * メイン関数
 * ============================================================================ */

int main(void) {
    printf("======================================================================\n");
    printf("パルス検出動作シミュレーション（C言語版）\n");
    printf("======================================================================\n");

    /* === パラメータ設定 === */
    double freq = 1000000.0;          /* 1MHz（SMC LECSA差動入力上限） */
    double duration = 10e-6;           /* 10μs */
    double rise_time = 20e-9;        /* 20ns（AM26LS31典型値） */
    double noise_amp = 0.05;          /* 差動ノイズ 50mV */
    double common_noise_amp = 0.5;    /* 同相ノイズ 500mV */
    double sample_rate = 100e6;       /* 100MHz = 10ns分解能 */

    printf("\n【入力条件】\n");
    printf("  パルス周波数: %.1f MHz\n", freq / 1e6);
    printf("  立ち上がり/立ち下がり時間: %.0f ns\n", rise_time * 1e9);
    printf("  シミュレーション時間: %.1f μs\n", duration * 1e6);
    printf("  サンプリングレート: %.0f MHz\n", sample_rate / 1e6);
    printf("  差動ノイズ: %.0f mV\n", noise_amp * 1e3);
    printf("  同相ノイズ: %.0f mV\n", common_noise_amp * 1e3);

    /* === 波形生成 === */
    DifferentialSample pp_wave[HISTORY_MAX];
    DifferentialSample np_wave[HISTORY_MAX];

    int count = generate_differential_pulse(
        pp_wave, HISTORY_MAX,
        freq, duration, rise_time,
        noise_amp, common_noise_amp, sample_rate, 42
    );

    /* NP波形を1/4周期ずらして2パルス方式をシミュレート */
    shift_waveform(np_wave, pp_wave, count, 0.25);

    /* === パルス検出器で処理 === */
    PulseDetector detector;
    pulse_detector_init(&detector, PULSE_MODE_CW_CCW);

    for (int i = 0; i < count; i++) {
        pulse_detector_feed(&detector, &pp_wave[i], &np_wave[i]);
    }

    /* === 結果表示 === */
    print_summary(&detector);

    return 0;
}
