/**
 * @file modbus_lecpa.c
 * @brief LECPAN1 Modbus通信（RS485）実装
 *
 * 依存: libmodbus (sudo apt-get install libmodbus-dev)
 * コンパイル時に -lmodbus が必要
 */

#include "modbus_lecpa.h"
#include <stdio.h>
#include <string.h>
#include <unistd.h>

int modbus_init(ModbusHandle *handle, const char *port, int baud, const int ids[NUM_AXES]) {
    handle->ctx = modbus_new_rtu(port, baud, 'N', 8, 1);
    if (handle->ctx == NULL) {
        perror("modbus_init: modbus_new_rtu failed");
        return -1;
    }

    /* レスポンスタイムアウト設定 (ms) */
    modbus_set_response_timeout(handle->ctx, 0, 500000);  /* 500ms */
    modbus_set_byte_timeout(handle->ctx, 0, 100000);      /* 100ms */

    if (modbus_connect(handle->ctx) == -1) {
        fprintf(stderr, "modbus_init: connection failed\n");
        modbus_free(handle->ctx);
        return -1;
    }

    memcpy(handle->slave_ids, ids, sizeof(int) * NUM_AXES);
    handle->connected = true;

    printf("Modbus initialized: port=%s, baud=%d\n", port, baud);
    printf("  Axis IDs: FL=%d, FR=%d, RL=%d, RR=%d\n",
           ids[0], ids[1], ids[2], ids[3]);
    return 0;
}

int modbus_read_position(ModbusHandle *handle, int axis, int32_t *pos) {
    if (!handle->connected || axis < 0 || axis >= NUM_AXES) return -1;

    modbus_set_slave(handle->ctx, handle->slave_ids[axis]);

    uint16_t regs[2];
    int rc = modbus_read_registers(handle->ctx, REG_CURRENT_POS_LO, 2, regs);
    if (rc == -1) {
        fprintf(stderr, "modbus_read_position axis=%d failed\n", axis);
        return -1;
    }

    /* 2レジスタを32bit符号付きに結合 */
    *pos = (int32_t)((regs[1] << 16) | regs[0]);
    return 0;
}

int modbus_read_all_positions(ModbusHandle *handle, int32_t pos[NUM_AXES]) {
    if (!handle->connected) return -1;

    int errors = 0;
    for (int i = 0; i < NUM_AXES; i++) {
        if (modbus_read_position(handle, i, &pos[i]) < 0) {
            errors++;
            pos[i] = 0;  /* エラー時は0とする */
        }
    }

    if (errors > 0) {
        fprintf(stderr, "modbus_read_all_positions: %d/%d axes failed\n", errors, NUM_AXES);
        return -1;
    }
    return 0;
}

void modbus_close(ModbusHandle *handle) {
    if (handle->connected && handle->ctx != NULL) {
        modbus_close(handle->ctx);
        modbus_free(handle->ctx);
        handle->ctx = NULL;
        handle->connected = false;
    }
}
