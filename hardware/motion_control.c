/**
 * motion_controller.c
 * Linux (Raspberry Pi等) 上で動作する簡易モーションコントローラ
 * ・台形加減速軌道生成
 * ・STEP/DIR/ENABLE GPIO制御
 * ・DIR setup time確保
 * ・前進→後退の安全な遷移（減速停止後に方向転換）
 */

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
#include <sys/time.h>
#include <sys/mman.h>
#include <time.h>
#include <math.h>

/* ============================================================
 *  ハードウェア抽象層（GPIO）
 *  Raspberry Pi 4/5 の GPIO メモリマップI/O 簡易実装
 *  実際のボードに合わせてピン番号を変更してください
 * ============================================================ */

#define GPIO_BASE_PI4  0xFE200000   /* Pi 4 の場合（Pi5は別） */
#define GPIO_BASE_PI5  0x1F000D0000  /* Pi 5（簡易版では usleep で代替推奨） */
#define BLOCK_SIZE     4096

/* 仮想アドレスへのポインタ（実際のGPIOマップ用） */
static volatile uint32_t *gpio = NULL;
static int gpio_fd = -1;

/* ピン定義（BCM番号） */
#define PIN_STEP   23
#define PIN_DIR    24
#define PIN_ENABLE 25

/* レジスタオフセット */
#define GPFSEL0    0x00
#define GPSET0     0x1C
#define GPCLR0     0x28
#define GPLEV0     0x34

static inline void gpio_set_output(int pin)
{
    int reg = pin / 10;
    int shift = (pin % 10) * 3;
    gpio[GPFSEL0 / 4 + reg] &= ~(7 << shift);
    gpio[GPFSEL0 / 4 + reg] |=  (1 << shift); /* 001 = output */
}

static inline void gpio_write(int pin, bool val)
{
    if (val)
        gpio[GPSET0 / 4] = (1 << pin);
    else
        gpio[GPCLR0 / 4] = (1 << pin);
}

/* sysfs版（root不要・汎用） */
static int sysfs_export(int pin)
{
    char path[64];
    int fd = open("/sys/class/gpio/export", O_WRONLY);
    if (fd < 0) return -1;
    char buf[4];
    int n = snprintf(buf, sizeof(buf), "%d", pin);
    write(fd, buf, n);
    close(fd);
    usleep(100000); /* export待ち */

    snprintf(path, sizeof(path), "/sys/class/gpio/gpio%d/direction", pin);
    fd = open(path, O_WRONLY);
    if (fd < 0) return -1;
    write(fd, "out", 3);
    close(fd);
    return 0;
}

static int sysfs_write(int pin, int val)
{
    char path[64];
    snprintf(path, sizeof(path), "/sys/class/gpio/gpio%d/value", pin);
    int fd = open(path, O_WRONLY);
    if (fd < 0) return -1;
    char buf[2] = { val ? '1' : '0', '\0' };
    write(fd, buf, 1);
    close(fd);
    return 0;
}

/* 実行環境に応じて切り替え（ここではsysfsをデフォルト使用） */
static void pinMode(int pin) { sysfs_export(pin); }
static void digitalWrite(int pin, int val) { sysfs_write(pin, val); }

/* ============================================================
 *  高精度スリープ（ナノ秒単位）
 * ============================================================ */
static inline void nsleep(long ns)
{
    struct timespec ts;
    ts.tv_sec  = ns / 1000000000L;
    ts.tv_nsec = ns % 1000000000L;
    while (nanosleep(&ts, &ts) < 0 && ts.tv_nsec > 0) {}
}

/* ============================================================
 *  台形加減速軌道生成（Trapezoidal Profile）
 * ============================================================ */

typedef struct {
    int32_t  target_pos;      /* 目標位置（パルス数、正=前進 負=後退） */
    uint32_t max_speed;       /* 最大速度 [pulse/s] */
    uint32_t accel;           /* 加速度 [pulse/s^2] */

    /* 内部状態 */
    int32_t  current_pos;
    int32_t  current_vel;     /* 現在速度 [pulse/s] */
    int32_t  dir;             /* +1 or -1 */
    uint32_t total_steps;
    uint32_t accel_steps;
    uint32_t decel_start;
    bool     running;
} Trajectory;

/**
 * 台形加減速パラメータを計算
 *  等加速度運動を仮定し、加速区間と減速区間のステップ数を事前算出
 */
void traj_init(Trajectory *t, int32_t target_pos,
               uint32_t max_speed, uint32_t accel)
{
    memset(t, 0, sizeof(*t));
    t->target_pos = target_pos;
    t->max_speed  = max_speed;
    t->accel      = accel;
    t->dir        = (target_pos >= 0) ? 1 : -1;
    t->total_steps = (uint32_t)labs(target_pos);

    /* 加速に必要なステップ数: n = v^2 / (2*a) */
    uint32_t accel_needed = (uint32_t)(((uint64_t)max_speed * max_speed)
                                       / (2ULL * accel));

    if (accel_needed >= t->total_steps / 2) {
        /* 三角形プロファイル（最高速度に到達しない） */
        t->accel_steps = t->total_steps / 2;
        t->decel_start = t->total_steps - t->accel_steps;
        t->max_speed   = (uint32_t)sqrt((double)accel * t->total_steps);
    } else {
        /* 台形プロファイル */
        t->accel_steps = accel_needed;
        t->decel_start = t->total_steps - accel_needed;
    }
    t->running = true;
}

/**
 * 1ステップ進めるごとに次のステップ間隔[ns]を返す
 *  返値: 次のSTEPパルスまでの待ち時間（ナノ秒）
 *        0 なら終了
 */
uint32_t traj_next_step_ns(Trajectory *t)
{
    if (!t->running || t->current_pos == t->target_pos) {
        t->running = false;
        return 0;
    }

    uint32_t step_num = (uint32_t)labs(t->current_pos);

    /* 速度決定 */
    if (step_num < t->accel_steps) {
        /* 加速区間 */
        t->current_vel = (int32_t)sqrt((double)2 * t->accel * (step_num + 1));
        if ((uint32_t)t->current_vel > t->max_speed)
            t->current_vel = (int32_t)t->max_speed;
    } else if (step_num >= t->decel_start) {
        /* 減速区間 */
        uint32_t decel_step = t->total_steps - step_num;
        t->current_vel = (int32_t)sqrt((double)2 * t->accel * decel_step);
        if (t->current_vel < 1) t->current_vel = 1;
    } else {
        /* 定速区間 */
        t->current_vel = (int32_t)t->max_speed;
    }

    /* 次のステップ間隔 = 1e9 / velocity */
    uint32_t interval_ns = (uint32_t)(1000000000LL / t->current_vel);

    /* 位置更新 */
    t->current_pos += t->dir;

    return interval_ns;
}

/* ============================================================
 *  モーションコントローラ本体
 * ============================================================ */

#define DIR_SETUP_US 5   /* DIR切り替え後→STEP出力までの待ち[μs] */

static bool g_enabled = false;

void motion_enable(bool en)
{
    digitalWrite(PIN_ENABLE, en ? 1 : 0);
    g_enabled = en;
    usleep(1000); /* ドライバの起動待ち */
}

/**
 * 指定位置まで台形加減速で移動
 *  target_pos: パルス数（正=DIR=H、負=DIR=L）
 */
void motion_move(Trajectory *traj)
{
    if (!g_enabled) {
        fprintf(stderr, "Error: driver is not enabled.\n");
        return;
    }

    /* 方向設定 */
    int dir_level = (traj->dir > 0) ? 1 : 0;
    digitalWrite(PIN_DIR, dir_level);
    usleep(DIR_SETUP_US); /* DIR setup time確保 */

    printf("Move start: target=%ld, max_speed=%u, accel=%u\n",
           (long)traj->target_pos, traj->max_speed, traj->accel);

    uint32_t dt_ns;
    while ((dt_ns = traj_next_step_ns(traj)) > 0) {
        /* STEP High */
        digitalWrite(PIN_STEP, 1);
        nsleep(1000); /* 1μs パルス幅（ドライバ仕様に応じて調整） */
        /* STEP Low */
        digitalWrite(PIN_STEP, 0);
        /* 次のステップまで待ち */
        nsleep(dt_ns);
    }

    printf("Move done: current_pos=%ld\n", (long)traj->current_pos);
}

/**
 * 安全な方向転換：一旦停止してから逆方向へ
 */
void motion_move_safe(int32_t target_pos, uint32_t max_speed, uint32_t accel)
{
    Trajectory traj;
    traj_init(&traj, target_pos, max_speed, accel);
    motion_move(&traj);
}

/* ============================================================
 *  main
 * ============================================================ */

int main(void)
{
    /* GPIO初期化 */
    pinMode(PIN_STEP);
    pinMode(PIN_DIR);
    pinMode(PIN_ENABLE);

    digitalWrite(PIN_STEP, 0);
    digitalWrite(PIN_DIR, 0);
    digitalWrite(PIN_ENABLE, 0);

    printf("Motion Controller started.\n");

    /* ドライバ有効化 */
    motion_enable(true);

    /* 例1: 前進 8000 パルス（max 4000 pulse/s, accel 8000 pulse/s^2） */
    motion_move_safe(8000, 4000, 8000);
    usleep(500000); /* 500ms 停止 */

    /* 例2: 後退 3000 パルス */
    motion_move_safe(-3000, 4000, 8000);
    usleep(500000);

    /* 例3: 短い往復（前進直後に後退 → 安全に減速停止後に方向転換） */
    motion_move_safe(500, 2000, 4000);
    usleep(100000);
    motion_move_safe(-500, 2000, 4000);

    /* ドライバ無効化 */
    motion_enable(false);

    printf("All motions completed.\n");
    return 0;
}
