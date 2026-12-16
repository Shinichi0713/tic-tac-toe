/**
 * i2c_burst_read.c
 * Linux I2C (i2c-dev) を使った burst read サンプル
 * 
 * ビルド: gcc -o i2c_burst_read i2c_burst_read.c
 * 実行:  sudo ./i2c_burst_read
 */

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <unistd.h>
#include <fcntl.h>
#include <sys/ioctl.h>
#include <linux/i2c-dev.h>
#include <linux/i2c.h>

/* I2Cバスをオープン */
int i2c_open(const char *bus_path)
{
    int fd = open(bus_path, O_RDWR);
    if (fd < 0) {
        perror("Failed to open I2C bus");
        return -1;
    }
    return fd;
}

/**
 * burst read (Repeated Start 付き)
 *  reg_addr: 読み出し開始レジスタアドレス
 *  buf     : 読み出しバッファ
 *  len     : 読み出しバイト数
 */
int i2c_burst_read(int fd, uint8_t dev_addr, uint8_t reg_addr,
                   uint8_t *buf, uint16_t len)
{
    struct i2c_msg msgs[2];
    struct i2c_rdwr_ioctl_data msgset;

    /* 1. レジスタアドレスを書く (Write) */
    msgs[0].addr  = dev_addr;
    msgs[0].flags = 0;          /* Write mode */
    msgs[0].len   = 1;
    msgs[0].buf   = &reg_addr;

    /* 2. 連続してデータを読む (Read, Repeated Start) */
    msgs[1].addr  = dev_addr;
    msgs[1].flags = I2C_M_RD; /* Read mode */
    msgs[1].len   = len;
    msgs[1].buf   = buf;

    msgset.msgs  = msgs;
    msgset.nmsgs = 2;

    if (ioctl(fd, I2C_RDWR, &msgset) < 0) {
        perror("I2C_RDWR ioctl failed");
        return -1;
    }
    return 0;
}

/* === センサー別ラッパー === */

/* ISM330DHCX: 自動インクリメントには reg | 0x80 が必要 */
int ism330dhcx_burst_read(int fd, uint8_t reg, uint8_t *buf, uint16_t len)
{
    /* BDU=1 にしておくと、burst read中のデータ整合性が保たれる */
    return i2c_burst_read(fd, 0x6A, reg | 0x80, buf, len);
}

/* ICM-20948: 自動インクリメントはデフォルト有効だが、念のため0x80を付与しても動作する */
int icm20948_burst_read(int fd, uint8_t reg, uint8_t *buf, uint16_t len)
{
    /* ICM-20948はBDUがないので、burst readの速さが重要 */
    return i2c_burst_read(fd, 0x69, reg | 0x80, buf, len);
}

/* 16bit値をリトルエンディアンで組み立て */
static inline int16_t le16_to_int16(uint8_t lo, uint8_t hi)
{
    return (int16_t)((uint16_t)lo | ((uint16_t)hi << 8));
}

int main(void)
{
    /* 使用するI2Cバスを指定 (ソフトウェアI2Cの場合は /dev/i2c-3 など) */
    const char *i2c_bus = "/dev/i2c-1";

    int fd = i2c_open(i2c_bus);
    if (fd < 0)
        return EXIT_FAILURE;

    /* ----------------------------------------
     * 例1: ISM330DHCX から加速度XYZを burst read
     * OUTX_L_A = 0x28 から 6バイト
     * ---------------------------------------- */
    uint8_t ax_buf[6];
    if (ism330dhcx_burst_read(fd, 0x28, ax_buf, 6) == 0) {
        int16_t ax = le16_to_int16(ax_buf[0], ax_buf[1]);
        int16_t ay = le16_to_int16(ax_buf[2], ax_buf[3]);
        int16_t az = le16_to_int16(ax_buf[4], ax_buf[5]);

        printf("=== ISM330DHCX Acceleration (raw 16bit) ===\n");
        printf("AX: %d\n", ax);
        printf("AY: %d\n", ay);
        printf("AZ: %d\n", az);
    }

    /* ----------------------------------------
     * 例2: ICM-20948 から加速度XYZを burst read
     * ACCEL_XOUT_H = 0x2D から 6バイト
     * ---------------------------------------- */
    uint8_t icm_buf[6];
    if (icm20948_burst_read(fd, 0x2D, icm_buf, 6) == 0) {
        /* ICM-20948のレジスタマップに合わせて順序を確認してください */
        int16_t ax = le16_to_int16(icm_buf[0], icm_buf[1]);
        int16_t ay = le16_to_int16(icm_buf[2], icm_buf[3]);
        int16_t az = le16_to_int16(icm_buf[4], icm_buf[5]);

        printf("\n=== ICM-20948 Acceleration (raw 16bit) ===\n");
        printf("AX: %d\n", ax);
        printf("AY: %d\n", ay);
        printf("AZ: %d\n", az);
    }

    close(fd);
    return EXIT_SUCCESS;
}
