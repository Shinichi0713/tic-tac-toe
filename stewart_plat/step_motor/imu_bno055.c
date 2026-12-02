/**
 * @file imu_bno055.c
 * @brief BNO055 IMU読み取り（I2C）実装
 *
 * コンパイル時に -li2c が必要（i2c-devライブラリ）
 */

#include "imu_bno055.h"
#include <stdio.h>
#include <stdlib.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <linux/i2c-dev.h>

/* BNO055レジスタ定義 */
#define BNO055_CHIP_ID_ADDR     0x00
#define BNO055_CHIP_ID          0xA0
#define BNO055_OPR_MODE_ADDR    0x3D
#define BNO055_SYS_TRIGGER_ADDR 0x3F
#define BNO055_EUL_HEADING_LSB  0x1A

/* 動作モード */
#define MODE_NDOF               0x0C
#define MODE_CONFIG             0x00

/**
 * @brief I2Cから1バイト読み取り
 */
static int i2c_read_byte(int fd, uint8_t reg, uint8_t *val) {
    if (write(fd, &reg, 1) != 1) return -1;
    if (read(fd, val, 1) != 1) return -1;
    return 0;
}

/**
 * @brief I2Cから連続読み取り
 */
static int i2c_read_bytes(int fd, uint8_t reg, uint8_t *buf, int len) {
    if (write(fd, &reg, 1) != 1) return -1;
    if (read(fd, buf, len) != len) return -1;
    return 0;
}

/**
 * @brief I2Cに1バイト書き込み
 */
static int i2c_write_byte(int fd, uint8_t reg, uint8_t val) {
    uint8_t buf[2] = {reg, val};
    if (write(fd, buf, 2) != 2) return -1;
    return 0;
}

int imu_init(IMUHandle *imu, const char *i2c_dev, int addr) {
    imu->initialized = false;

    imu->fd = open(i2c_dev, O_RDWR);
    if (imu->fd < 0) {
        perror("imu_init: open i2c device failed");
        return -1;
    }

    if (ioctl(imu->fd, I2C_SLAVE, addr) < 0) {
        perror("imu_init: ioctl I2C_SLAVE failed");
        close(imu->fd);
        return -1;
    }

    /* チップID確認 */
    uint8_t chip_id;
    if (i2c_read_byte(imu->fd, BNO055_CHIP_ID_ADDR, &chip_id) < 0) {
        fprintf(stderr, "imu_init: failed to read chip ID\n");
        close(imu->fd);
        return -1;
    }
    if (chip_id != BNO055_CHIP_ID) {
        fprintf(stderr, "imu_init: unexpected chip ID 0x%02X (expected 0x%02X)\n",
                chip_id, BNO055_CHIP_ID);
        close(imu->fd);
        return -1;
    }

    /* コンフィグモード → NDOFモード */
    i2c_write_byte(imu->fd, BNO055_OPR_MODE_ADDR, MODE_CONFIG);
    usleep(20000);  /* 20ms */
    i2c_write_byte(imu->fd, BNO055_OPR_MODE_ADDR, MODE_NDOF);
    usleep(800000); /* 800ms: NDOFキャリブレーション待ち */

    imu->pitch_deg = 0.0;
    imu->roll_deg = 0.0;
    imu->heading_deg = 0.0;
    imu->initialized = true;

    printf("IMU initialized: chip_id=0x%02X, mode=NDOF\n", chip_id);
    return 0;
}

int imu_read(IMUHandle *imu) {
    if (!imu->initialized) return -1;

    uint8_t buf[6];
    if (i2c_read_bytes(imu->fd, BNO055_EUL_HEADING_LSB, buf, 6) < 0) {
        fprintf(stderr, "imu_read: failed to read EUL data\n");
        return -1;
    }

    /* BNO055 EULフォーマット: LSB first, 1 LSB = 1/16 degree */
    int16_t heading_raw = (int16_t)((buf[1] << 8) | buf[0]);
    int16_t roll_raw    = (int16_t)((buf[3] << 8) | buf[2]);
    int16_t pitch_raw   = (int16_t)((buf[5] << 8) | buf[4]);

    imu->heading_deg = heading_raw / 16.0;
    imu->roll_deg    = roll_raw    / 16.0;
    imu->pitch_deg   = pitch_raw   / 16.0;

    return 0;
}

void imu_close(IMUHandle *imu) {
    if (imu->initialized && imu->fd >= 0) {
        close(imu->fd);
        imu->fd = -1;
        imu->initialized = false;
    }
}
