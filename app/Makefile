CC ?= aarch64-linux-gnu-gcc
CFLAGS ?= -O2 -Wall -Wextra -Iinclude -D_GNU_SOURCE
LDFLAGS ?= -lpthread -lm

SRC_DIR = src
BUILD_DIR = build
BIN = multisensor_app

SRCS = \
	$(SRC_DIR)/cam_ringbuf.c \
	$(SRC_DIR)/cam_capture.c \
	$(SRC_DIR)/imu_ringbuf.c \
	$(SRC_DIR)/imu_capture.c \
	$(SRC_DIR)/sensor_fusion.c \
	$(SRC_DIR)/cam_relay.c \
	$(SRC_DIR)/main.c

OBJS = $(SRCS:$(SRC_DIR)/%.c=$(BUILD_DIR)/%.o)

.PHONY: all clean host

# 默认目标：交叉编译到 aarch64（RK3588板子上跑）
all: $(BUILD_DIR) $(BIN)

# host 目标：用本机 gcc 编译，仅用于语法检查/本机mock测试，
# 板子上真实的 V4L2/IMU 设备节点在本机不存在，跑不出真实数据
host:
	$(MAKE) CC=gcc all

$(BUILD_DIR):
	mkdir -p $(BUILD_DIR)

$(BUILD_DIR)/%.o: $(SRC_DIR)/%.c
	$(CC) $(CFLAGS) -c $< -o $@

$(BIN): $(OBJS)
	$(CC) $(OBJS) -o $(BIN) $(LDFLAGS)

clean:
	rm -rf $(BUILD_DIR) $(BIN)
