# Makefile for 4-axis table leveling controller
# Raspberry Pi 4 + BNO055 IMU + LECPAN1 x4 (RS485 Modbus)
#
# Prerequisites:
#   sudo apt-get install libmodbus-dev pigpio libpigpio-dev
#
# Build:
#   make
#
# Run:
#   sudo ./table_leveling_controller

CC = gcc
CFLAGS = -Wall -Wextra -O2 -std=c11
LDFLAGS = -lmodbus -lpigpio -lrt -lpthread -li2c -lm

TARGET = table_leveling_controller

SRCS = table_leveling_controller.c        pid_controller.c        imu_bno055.c        modbus_lecpa.c        pulse_output.c

OBJS = $(SRCS:.c=.o)

.PHONY: all clean

all: $(TARGET)

$(TARGET): $(OBJS)
	$(CC) $(OBJS) -o $@ $(LDFLAGS)

%.o: %.c
	$(CC) $(CFLAGS) -c $< -o $@

clean:
	rm -f $(OBJS) $(TARGET)

# Individual module compilation rules (for incremental build)
pid_controller.o: pid_controller.c pid_controller.h
imu_bno055.o: imu_bno055.c imu_bno055.h
modbus_lecpa.o: modbus_lecpa.c modbus_lecpa.h
pulse_output.o: pulse_output.c pulse_output.h
table_leveling_controller.o: table_leveling_controller.c     pid_controller.h imu_bno055.h modbus_lecpa.h pulse_output.h
