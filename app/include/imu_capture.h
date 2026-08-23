#ifndef __IMU_CAPTURE_H__
#define __IMU_CAPTURE_H__

/*
 * imu_capture.h — /dev/imu0 读取线程
 *
 * 阻塞 read() 内核字符设备（mpu6050_ts.c 里实现的 /dev/imu0），
 * 每次读到的 struct imu_sample（与内核结构体二进制布局一致）
 * push 进用户态 imu_ringbuf_t，供 sensor_fusion.c 查询。
 */

#include <pthread.h>
#include <stdbool.h>
#include "imu_ringbuf.h"

typedef struct {
	const char   *dev_path;   /* /dev/imu0 */
	imu_ringbuf_t *ringbuf;

	pthread_t    thread;
	volatile bool running;
	int          fd;
} imu_capture_ctx_t;

int  imu_capture_init(imu_capture_ctx_t *ctx, const char *dev_path,
		       imu_ringbuf_t *ringbuf);
int  imu_capture_start(imu_capture_ctx_t *ctx);
void imu_capture_stop(imu_capture_ctx_t *ctx);

#endif /* __IMU_CAPTURE_H__ */
