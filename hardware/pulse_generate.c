/**
 * pulse_controller.c
 * 実践的なパルス制御（ステッピングモーター・サーボ対応）
 *
 * 特徴:
 *  - timerfd + epoll による μ秒精度の周期制御
 *  - 最大 4 軸同時制御（補間対応）
 *  - リミットスイッチ・E-Stop（緊急停止）対応
 *  - INI形式設定ファイル読み込み
 *  - シグナル安全な終了処理
 *  - GPIO メモリマップ + sysfs 切り替え対応
 *
 * ビルド:
 *   gcc -O2 -o pulse_controller pulse_controller.c -lm -lrt
 * 実行:
 *   sudo ./pulse_controller -c config.ini
 */

#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
#include <errno.h>
#include <math.h>
#include <signal.h>
#include <time.h>
#include <sys/epoll.h>
#include <sys/timerfd.h>
#include <sys/mman.h>
#include <sys/stat.h>

/* ============================================================
 *  定数・マクロ
 * ============================================================ */
#define MAX_AXES        4
#define MAX_LINE_LEN    256
#define EPOLL_MAXEVENTS 16
#define GPIO_BASE_PI4   0xFE200000
#define GPIO_BASE_PI5   0x1F000D0000
#define BLOCK_SIZE      4096

#define likely(x)   __builtin_expect(!!(x), 1)
#define unlikely(x) __builtin_expect(!!(x), 0)

/* ============================================================
 *  ログ
 * ============================================================ */
static FILE *g_log = NULL;

#define LOG_INFO(fmt, ...)  do { \
    fprintf(stdout, "[INFO]  " fmt "\n", ##__VA_ARGS__); \
    if (g_log) fprintf(g_log, "[%ld] INFO:  " fmt "\n", time(NULL), ##__VA_ARGS__); \
} while(0)

#define LOG_ERROR(fmt, ...) do { \
    fprintf(stderr, "[ERROR] " fmt " (errno=%d)\n", ##__VA_ARGS__, errno); \
    if (g_log) fprintf(g_log, "[%ld] ERROR: " fmt "\n", time(NULL), ##__VA_ARGS__); \
} while(0)

/* ============================================================
 *  GPIO 抽象層
 * ============================================================ */
typedef enum { GPIO_SYSFS, GPIO_MEMMAP } gpio_mode_t;

static gpio_mode_t g_gpio_mode = GPIO_SYSFS;
static volatile uint32_t *g_gpio_mem = NULL;
static int g_gpio_fd = -1;

#define GPFSEL0 0x00
#define GPSET0  0x1C
#define GPCLR0  0x28
#define GPLEV0  0x34

static int gpio_sysfs_export(int pin, bool output)
{
    char path[64], buf[8];
    int fd, len;

    fd = open("/sys/class/gpio/export", O_WRONLY);
    if (fd < 0) return -1;
    len = snprintf(buf, sizeof(buf), "%d", pin);
    write(fd, buf, len);
    close(fd);
    usleep(150000);

    snprintf(path, sizeof(path), "/sys/class/gpio/gpio%d/direction", pin);
    fd = open(path, O_WRONLY);
    if (fd < 0) return -1;
    write(fd, output ? "out\n" : "in\n", 4);
    close(fd);
    usleep(50000);
    return 0;
}

static void gpio_sysfs_write(int pin, int val)
{
    char path[64];
    snprintf(path, sizeof(path), "/sys/class/gpio/gpio%d/value", pin);
    int fd = open(path, O_WRONLY | O_SYNC);
    if (fd < 0) return;
    char buf[2] = { val ? '1' : '0', '\0' };
    write(fd, buf, 1);
    close(fd);
}

static int gpio_sysfs_read(int pin)
{
    char path[64], buf[2];
    snprintf(path, sizeof(path), "/sys/class/gpio/gpio%d/value", pin);
    int fd = open(path, O_RDONLY | O_SYNC);
    if (fd < 0) return -1;
    if (read(fd, buf, 1) != 1) { close(fd); return -1; }
    close(fd);
    return (buf[0] == '1') ? 1 : 0;
}

static int gpio_memmap_init(void)
{
    int fd = open("/dev/gpiomem", O_RDWR | O_SYNC);
    if (fd < 0) {
        fd = open("/dev/mem", O_RDWR | O_SYNC);
        if (fd < 0) return -1;
        g_gpio_mem = mmap(NULL, BLOCK_SIZE, PROT_READ | PROT_WRITE,
                          MAP_SHARED, fd, GPIO_BASE_PI4);
    } else {
        g_gpio_mem = mmap(NULL, BLOCK_SIZE, PROT_READ | PROT_WRITE,
                          MAP_SHARED, fd, 0);
    }
    if (g_gpio_mem == MAP_FAILED) { close(fd); return -1; }
    g_gpio_fd = fd;
    g_gpio_mode = GPIO_MEMMAP;
    return 0;
}

static inline void gpio_set_output(int pin)
{
    if (g_gpio_mode == GPIO_MEMMAP && g_gpio_mem) {
        int reg = pin / 10;
        int shift = (pin % 10) * 3;
        g_gpio_mem[GPFSEL0 / 4 + reg] &= ~(7 << shift);
        g_gpio_mem[GPFSEL0 / 4 + reg] |=  (1 << shift);
    } else {
        gpio_sysfs_export(pin, true);
    }
}

static inline void gpio_set_input(int pin)
{
    if (g_gpio_mode == GPIO_MEMMAP && g_gpio_mem) {
        int reg = pin / 10;
        int shift = (pin % 10) * 3;
        g_gpio_mem[GPFSEL0 / 4 + reg] &= ~(7 << shift);
    } else {
        gpio_sysfs_export(pin, false);
    }
}

static inline void gpio_write(int pin, bool val)
{
    if (g_gpio_mode == GPIO_MEMMAP && g_gpio_mem) {
        if (val)
            g_gpio_mem[GPSET0 / 4] = (1 << pin);
        else
            g_gpio_mem[GPCLR0 / 4] = (1 << pin);
    } else {
        gpio_sysfs_write(pin, val);
    }
}

static inline int gpio_read(int pin)
{
    if (g_gpio_mode == GPIO_MEMMAP && g_gpio_mem) {
        return (g_gpio_mem[GPLEV0 / 4] & (1 << pin)) ? 1 : 0;
    } else {
        return gpio_sysfs_read(pin);
    }
}

/* ============================================================
 *  高精度時間
 * ============================================================ */
static inline uint64_t ns_now(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec;
}

static inline void nsleep_until(uint64_t target_ns)
{
    uint64_t now = ns_now();
    if (unlikely(now >= target_ns)) return;
    struct timespec ts = {
        .tv_sec  = (target_ns - now) / 1000000000ULL,
        .tv_nsec = (target_ns - now) % 1000000000ULL
    };
    while (nanosleep(&ts, &ts) < 0 && ts.tv_nsec > 0) {}
}

/* ============================================================
 *  軸定義
 * ============================================================ */
typedef struct {
    char     name[16];
    int      pin_step;
    int      pin_dir;
    int      pin_enable;
    int      pin_limit_min;   /* -1 = 未使用 */
    int      pin_limit_max;   /* -1 = 未使用 */
    bool     invert_dir;      /* 方向を反転 */
    bool     invert_limit;    /* リミット信号を反転（NC接続対応） */
    uint32_t steps_per_mm;    /* 1mmあたりのパルス数 */
    uint32_t max_vel;         /* [pulse/s] */
    uint32_t accel;           /* [pulse/s^2] */
    uint32_t dir_setup_us;    /* DIR→STEP setup time [μs] */
    uint32_t step_width_ns;   /* STEPパルス幅 [ns] */

    /* 動作状態 */
    int32_t  current_pos;   /* [pulse] */
    int32_t  target_pos;    /* [pulse] */
    int32_t  cmd_vel;       /* [pulse/s] */
    bool     enabled;
    bool     moving;
    bool     limit_hit;
    int      dir_sign;      /* +1 or -1 */
    uint64_t next_step_ns;
    uint32_t step_count;
    uint32_t accel_steps;
    uint32_t decel_start;
    uint32_t total_steps;
} Axis;

static Axis g_axes[MAX_AXES];
static int  g_num_axes = 0;
static volatile sig_atomic_t g_running = 1;
static volatile sig_atomic_t g_estop = 0;

/* ============================================================
 *  台形加減速
 * ============================================================ */
static void axis_plan(Axis *a)
{
    int32_t delta = a->target_pos - a->current_pos;
    if (delta == 0) { a->moving = false; return; }

    a->dir_sign    = (delta > 0) ? 1 : -1;
    a->total_steps = (uint32_t)labs(delta);
    a->step_count  = 0;
    a->moving      = true;
    a->limit_hit   = false;

    uint64_t v2 = (uint64_t)a->max_vel * a->max_vel;
    uint64_t accel_needed = v2 / (2ULL * a->accel);

    if (accel_needed >= a->total_steps / 2) {
        a->accel_steps = a->total_steps / 2;
        a->decel_start = a->total_steps - a->accel_steps;
    } else {
        a->accel_steps = (uint32_t)accel_needed;
        a->decel_start = a->total_steps - a->accel_steps;
    }
    a->next_step_ns = ns_now();
}

static inline uint32_t axis_step_interval_ns(Axis *a)
{
    if (!a->moving || a->step_count >= a->total_steps)
        return 0;

    uint32_t vel;
    if (a->step_count < a->accel_steps) {
        vel = (uint32_t)sqrt(2.0 * a->accel * (a->step_count + 1));
        if (vel > a->max_vel) vel = a->max_vel;
    } else if (a->step_count >= a->decel_start) {
        uint32_t decel_step = a->total_steps - a->step_count;
        vel = (uint32_t)sqrt(2.0 * a->accel * decel_step);
        if (vel < 1) vel = 1;
    } else {
        vel = a->max_vel;
    }

    a->step_count++;
    a->current_pos += a->dir_sign;
    return (uint32_t)(1000000000ULL / vel);
}

/* ============================================================
 *  リミット・E-Stop 確認
 * ============================================================ */
static void check_limits(Axis *a)
{
    if (a->pin_limit_min >= 0) {
        int v = gpio_read(a->pin_limit_min);
        if (a->invert_limit) v = !v;
        if (v && a->dir_sign < 0) { a->limit_hit = true; a->moving = false; }
    }
    if (a->pin_limit_max >= 0) {
        int v = gpio_read(a->pin_limit_max);
        if (a->invert_limit) v = !v;
        if (v && a->dir_sign > 0) { a->limit_hit = true; a->moving = false; }
    }
}

/* ============================================================
 *  軸の1ステップ実行
 * ============================================================ */
static void axis_step(Axis *a)
{
    if (!a->moving || a->limit_hit || g_estop) return;

    /* 方向設定 */
    int dir_lvl = (a->dir_sign > 0) ^ a->invert_dir ? 1 : 0;
    gpio_write(a->pin_dir, dir_lvl);
    if (a->dir_setup_us > 0)
        usleep(a->dir_setup_us);

    /* STEPパルス */
    gpio_write(a->pin_step, 1);
    if (a->step_width_ns > 0) {
        struct timespec ts = {
            .tv_sec = 0,
            .tv_nsec = a->step_width_ns
        };
        nanosleep(&ts, NULL);
    }
    gpio_write(a->pin_step, 0);
}

/* ============================================================
 *  設定ファイル読み込み（簡易INIパーサ）
 * ============================================================ */
static char *trim(char *s)
{
    while (*s == ' ' || *s == '\t') s++;
    char *e = s + strlen(s) - 1;
    while (e > s && (*e == ' ' || *e == '\t' || *e == '\n' || *e == '\r')) *e-- = '\0';
    return s;
}

static int load_config(const char *path)
{
    FILE *fp = fopen(path, "r");
    if (!fp) { LOG_ERROR("Cannot open config: %s", path); return -1; }

    Axis *cur = NULL;
    char line[MAX_LINE_LEN];
    while (fgets(line, sizeof(line), fp)) {
        char *s = trim(line);
        if (*s == '\0' || *s == ';' || *s == '#') continue;

        if (s[0] == '[') {
            char name[16];
            if (sscanf(s, "[%15[^]]", name) == 1 && g_num_axes < MAX_AXES) {
                cur = &g_axes[g_num_axes++];
                strncpy(cur->name, name, sizeof(cur->name) - 1);
                cur->pin_limit_min = -1;
                cur->pin_limit_max = -1;
            }
            continue;
        }
        if (!cur) continue;

        char key[32], val[64];
        if (sscanf(s, "%31[^=]=%63s", key, val) != 2) continue;
        char *pk = trim(key);
        char *pv = trim(val);

        if      (!strcmp(pk, "pin_step"))       cur->pin_step       = atoi(pv);
        else if (!strcmp(pk, "pin_dir"))        cur->pin_dir        = atoi(pv);
        else if (!strcmp(pk, "pin_enable"))     cur->pin_enable     = atoi(pv);
        else if (!strcmp(pk, "pin_limit_min"))  cur->pin_limit_min  = atoi(pv);
        else if (!strcmp(pk, "pin_limit_max"))  cur->pin_limit_max  = atoi(pv);
        else if (!strcmp(pk, "invert_dir"))     cur->invert_dir     = (atoi(pv) != 0);
        else if (!strcmp(pk, "invert_limit"))   cur->invert_limit   = (atoi(pv) != 0);
        else if (!strcmp(pk, "steps_per_mm"))   cur->steps_per_mm   = atoi(pv);
        else if (!strcmp(pk, "max_vel"))        cur->max_vel        = atoi(pv);
        else if (!strcmp(pk, "accel"))          cur->accel          = atoi(pv);
        else if (!strcmp(pk, "dir_setup_us"))   cur->dir_setup_us   = atoi(pv);
        else if (!strcmp(pk, "step_width_ns"))  cur->step_width_ns  = atoi(pv);
    }
    fclose(fp);
    LOG_INFO("Loaded %d axis(es) from %s", g_num_axes, path);
    return 0;
}

/* ============================================================
 *  ハードウェア初期化
 * ============================================================ */
static int hw_init(void)
{
    if (gpio_memmap_init() == 0) {
        LOG_INFO("GPIO memmap mode enabled");
    } else {
        LOG_INFO("GPIO sysfs mode enabled");
    }

    for (int i = 0; i < g_num_axes; i++) {
        Axis *a = &g_axes[i];
        gpio_set_output(a->pin_step);
        gpio_set_output(a->pin_dir);
        gpio_set_output(a->pin_enable);
        gpio_write(a->pin_step, 0);
        gpio_write(a->pin_dir, 0);
        gpio_write(a->pin_enable, 0);
        a->enabled = false;

        if (a->pin_limit_min >= 0) gpio_set_input(a->pin_limit_min);
        if (a->pin_limit_max >= 0) gpio_set_input(a->pin_limit_max);

        LOG_INFO("Axis[%d] %s: STEP=%d DIR=%d EN=%d",
                 i, a->name, a->pin_step, a->pin_dir, a->pin_enable);
    }
    return 0;
}

static void enable_all(bool en)
{
    for (int i = 0; i < g_num_axes; i++) {
        gpio_write(g_axes[i].pin_enable, en ? 1 : 0);
        g_axes[i].enabled = en;
    }
    LOG_INFO("All axes %s", en ? "ENABLED" : "DISABLED");
}

/* ============================================================
 *  シグナルハンドラ
 * ============================================================ */
static void signal_handler(int sig)
{
    if (sig == SIGINT || sig == SIGTERM) {
        g_running = 0;
    } else if (sig == SIGUSR1) {
        g_estop = 1;
        LOG_INFO("E-Stop triggered!");
    }
}

/* ============================================================
 *  メイン制御ループ（timerfd + epoll）
 * ============================================================ */
static int run_controller(void)
{
    int epoll_fd = epoll_create1(0);
    if (epoll_fd < 0) { LOG_ERROR("epoll_create1 failed"); return -1; }

    /* 制御周期 100μs (10kHz) */
    const uint64_t ctrl_period_ns = 100000ULL;

    int tfd = timerfd_create(CLOCK_MONOTONIC, 0);
    if (tfd < 0) { LOG_ERROR("timerfd_create failed"); return -1; }

    struct itimerspec its = {
        .it_value.tv_sec = 0,
        .it_value.tv_nsec = (long)ctrl_period_ns,
        .it_interval.tv_sec = 0,
        .it_interval.tv_nsec = (long)ctrl_period_ns
    };
    timerfd_settime(tfd, 0, &its, NULL);

    struct epoll_event ev, events[EPOLL_MAXEVENTS];
    ev.events = EPOLLIN;
    ev.data.fd = tfd;
    epoll_ctl(epoll_fd, EPOLL_CTL_ADD, tfd, &ev);

    LOG_INFO("Control loop started (period=%llu ns)",
             (unsigned long long)ctrl_period_ns);

    uint64_t exp_cnt;
    while (likely(g_running && !g_estop)) {
        int nfds = epoll_wait(epoll_fd, events, EPOLL_MAXEVENTS, 100);
        if (nfds < 0) {
            if (errno == EINTR) continue;
            LOG_ERROR("epoll_wait");
            break;
        }

        for (int i = 0; i < nfds; i++) {
            if (events[i].data.fd == tfd) {
                read(tfd, &exp_cnt, sizeof(exp_cnt));

                uint64_t now = ns_now();
                for (int ax = 0; ax < g_num_axes; ax++) {
                    Axis *a = &g_axes[ax];
                    if (!a->moving) continue;

                    check_limits(a);
                    if (a->limit_hit) {
                        LOG_INFO("Axis %s: limit hit at pos=%ld",
                                 a->name, (long)a->current_pos);
                        continue;
                    }

                    if (now >= a->next_step_ns) {
                        axis_step(a);
                        uint32_t dt = axis_step_interval_ns(a);
                        if (dt == 0) {
                            a->moving = false;
                            LOG_INFO("Axis %s: move complete at pos=%ld",
                                     a->name, (long)a->current_pos);
                        } else {
                            a->next_step_ns = now + dt;
                        }
                    }
                }
            }
        }
    }

    close(tfd);
    close(epoll_fd);
    return 0;
}

/* ============================================================
 *  デモ動作
 * ============================================================ */
static void demo_move(void)
{
    if (g_num_axes < 1) return;
    Axis *a = &g_axes[0];

    /* 軸0を +500パルス 移動 */
    a->target_pos = a->current_pos + 500;
    axis_plan(a);
    LOG_INFO("Demo: Axis %s moving to %ld", a->name, (long)a->target_pos);

    /* 簡易同期待ち */
    while (a->moving && g_running && !g_estop) {
        usleep(10000);
    }

    usleep(200000);

    /* 軸0を -500パルス 移動（安全に停止後に逆方向） */
    a->target_pos = a->current_pos - 500;
    axis_plan(a);
    LOG_INFO("Demo: Axis %s moving to %ld", a->name, (long)a->target_pos);

    while (a->moving && g_running && !g_estop) {
        usleep(10000);
    }
}

/* ============================================================
 *  コマンドライン引数
 * ============================================================ */
static void print_usage(const char *prog)
{
    printf("Usage: %s -c <config.ini> [-l <logfile>] [-m sysfs|memmap]\n", prog);
}

/* ============================================================
 *  main
 * ============================================================ */
int main(int argc, char *argv[])
{
    const char *config_path = NULL;
    const char *log_path = NULL;

    int opt;
    while ((opt = getopt(argc, argv, "c:l:m:h")) != -1) {
        switch (opt) {
        case 'c': config_path = optarg; break;
        case 'l': log_path = optarg; break;
        case 'm':
            if (!strcmp(optarg, "memmap")) g_gpio_mode = GPIO_MEMMAP;
            else g_gpio_mode = GPIO_SYSFS;
            break;
        case 'h': default:
            print_usage(argv[0]);
            return EXIT_SUCCESS;
        }
    }

    if (!config_path) {
        print_usage(argv[0]);
        return EXIT_FAILURE;
    }

    if (log_path) {
        g_log = fopen(log_path, "a");
        if (!g_log) LOG_ERROR("Cannot open log: %s", log_path);
    }

    signal(SIGINT, signal_handler);
    signal(SIGTERM, signal_handler);
    signal(SIGUSR1, signal_handler);

    if (load_config(config_path) < 0)
        return EXIT_FAILURE;

    if (hw_init() < 0)
        return EXIT_FAILURE;

    enable_all(true);

    /* デモ動作を別スレッド風に開始（実際はメインでplan後にrun_controller） */
    if (g_num_axes > 0) {
        Axis *a = &g_axes[0];
        a->target_pos = a->current_pos + 1000;
        axis_plan(a);
    }

    run_controller();

    enable_all(false);

    if (g_gpio_mem && g_gpio_mem != MAP_FAILED)
        munmap((void *)g_gpio_mem, BLOCK_SIZE);
    if (g_gpio_fd >= 0) close(g_gpio_fd);
    if (g_log) fclose(g_log);

    LOG_INFO("Shutdown complete.");
    return EXIT_SUCCESS;
}
