#ifndef __IMU_RINGBUF_H__
#define __IMU_RINGBUF_H__

/*
 * imu_ringbuf.h — IMU样本环形队列（用户态侧）
 *
 * 内核 mpu6050_ts.c 的 kfifo 已经在内核态做过一次"丢旧留新"，
 * 这里在用户态再放一层更长的历史窗口缓冲，供 sensor_fusion.c
 * 按时间戳去查找与某一帧摄像头画面最接近的IMU样本（时间戳对齐）。
 */

#include <stdint.h>
#include <pthread.h>
#include <stdbool.h>

#define IMU_RINGBUF_CAPACITY   64  /* 200Hz采样下能覆盖约320ms历史，够用于对齐 */

typedef struct {
	int16_t  accel_x, accel_y, accel_z;
	int16_t  gyro_x, gyro_y, gyro_z;
	int16_t  temp;
	uint64_t timestamp_ns;
} imu_sample_t;

typedef struct {
	imu_sample_t slots[IMU_RINGBUF_CAPACITY];
	uint32_t head, tail, count;
	pthread_mutex_t mutex;
} imu_ringbuf_t;

int  imu_ringbuf_init(imu_ringbuf_t *rb);
void imu_ringbuf_destroy(imu_ringbuf_t *rb);
int  imu_ringbuf_push(imu_ringbuf_t *rb, const imu_sample_t *sample);

/*
 * 在缓冲区里查找时间戳最接近 target_ts_ns 的样本，
 * 返回该样本，并输出实际的时间差(ns，可能为负)到 *diff_ns。
 * 找不到（缓冲为空）返回 -1。
 */
int imu_ringbuf_find_nearest(imu_ringbuf_t *rb, uint64_t target_ts_ns,
			      imu_sample_t *out, int64_t *diff_ns);

#endif /* __IMU_RINGBUF_H__ */
