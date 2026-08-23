#include "imu_ringbuf.h"
#include <string.h>
#include <stdlib.h>

int imu_ringbuf_init(imu_ringbuf_t *rb)
{
	if (!rb)
		return -1;
	memset(rb, 0, sizeof(*rb));
	pthread_mutex_init(&rb->mutex, NULL);
	return 0;
}

void imu_ringbuf_destroy(imu_ringbuf_t *rb)
{
	if (!rb)
		return;
	pthread_mutex_destroy(&rb->mutex);
}

int imu_ringbuf_push(imu_ringbuf_t *rb, const imu_sample_t *sample)
{
	if (!rb || !sample)
		return -1;

	pthread_mutex_lock(&rb->mutex);

	if (rb->count == IMU_RINGBUF_CAPACITY) {
		/* 丢最老样本，同cam_ringbuf一致的"丢旧留新"策略 */
		rb->head = (rb->head + 1) % IMU_RINGBUF_CAPACITY;
		rb->count--;
	}

	rb->slots[rb->tail] = *sample;
	rb->tail = (rb->tail + 1) % IMU_RINGBUF_CAPACITY;
	rb->count++;

	pthread_mutex_unlock(&rb->mutex);
	return 0;
}

int imu_ringbuf_find_nearest(imu_ringbuf_t *rb, uint64_t target_ts_ns,
			      imu_sample_t *out, int64_t *diff_ns)
{
	uint32_t i;
	int64_t best_diff = 0;
	bool found = false;

	if (!rb || !out)
		return -1;

	pthread_mutex_lock(&rb->mutex);

	if (rb->count == 0) {
		pthread_mutex_unlock(&rb->mutex);
		return -1;
	}

	for (i = 0; i < rb->count; i++) {
		uint32_t idx = (rb->head + i) % IMU_RINGBUF_CAPACITY;
		int64_t diff = (int64_t)rb->slots[idx].timestamp_ns -
			       (int64_t)target_ts_ns;
		int64_t abs_diff = diff < 0 ? -diff : diff;

		if (!found || abs_diff < (best_diff < 0 ? -best_diff : best_diff)) {
			*out = rb->slots[idx];
			best_diff = diff;
			found = true;
		}
	}

	pthread_mutex_unlock(&rb->mutex);

	if (diff_ns)
		*diff_ns = best_diff;

	return found ? 0 : -1;
}
