#include "cam_ringbuf.h"
#include <stdlib.h>
#include <string.h>
#include <stdio.h>

int cam_ringbuf_init(cam_ringbuf_t *rb)
{
	if (!rb)
		return -1;

	memset(rb, 0, sizeof(*rb));
	pthread_mutex_init(&rb->mutex, NULL);
	pthread_cond_init(&rb->cond, NULL);
	return 0;
}

void cam_ringbuf_destroy(cam_ringbuf_t *rb)
{
	uint32_t i;

	if (!rb)
		return;

	pthread_mutex_lock(&rb->mutex);
	for (i = 0; i < rb->count; i++) {
		uint32_t idx = (rb->head + i) % CAM_RINGBUF_CAPACITY;
		free(rb->slots[idx].data);
		rb->slots[idx].data = NULL;
	}
	rb->count = 0;
	rb->head = rb->tail = 0;
	pthread_mutex_unlock(&rb->mutex);

	pthread_mutex_destroy(&rb->mutex);
	pthread_cond_destroy(&rb->cond);
}

int cam_ringbuf_push(cam_ringbuf_t *rb, const frame_ctx_t *frame)
{
	if (!rb || !frame)
		return -1;

	pthread_mutex_lock(&rb->mutex);

	if (rb->count == CAM_RINGBUF_CAPACITY) {
		/* 队满：丢弃最老一帧（head位置），腾出空间给新帧。
		 * 这就是"只保留最新帧"策略的核心，对应
		 * ai_sourcedataWaitOrClearBufferByChannelIdDmcImpl 里
		 * max_clear = count - 1 的思路，这里简化为每次push时丢1帧。 */
		free(rb->slots[rb->head].data);
		rb->slots[rb->head].data = NULL;
		rb->head = (rb->head + 1) % CAM_RINGBUF_CAPACITY;
		rb->count--;
		rb->total_dropped++;
	}

	rb->slots[rb->tail] = *frame;
	rb->tail = (rb->tail + 1) % CAM_RINGBUF_CAPACITY;
	rb->count++;
	rb->total_pushed++;

	pthread_cond_signal(&rb->cond);
	pthread_mutex_unlock(&rb->mutex);
	return 0;
}

int cam_ringbuf_pop(cam_ringbuf_t *rb, frame_ctx_t *frame, bool block)
{
	if (!rb || !frame)
		return -1;

	pthread_mutex_lock(&rb->mutex);

	if (rb->count == 0) {
		if (!block) {
			pthread_mutex_unlock(&rb->mutex);
			return -1;
		}
		while (rb->count == 0)
			pthread_cond_wait(&rb->cond, &rb->mutex);
	}

	*frame = rb->slots[rb->head];
	rb->slots[rb->head].data = NULL; /* 所有权转移给调用者，避免重复free */
	rb->head = (rb->head + 1) % CAM_RINGBUF_CAPACITY;
	rb->count--;

	pthread_mutex_unlock(&rb->mutex);
	return 0;
}

uint32_t cam_ringbuf_count(cam_ringbuf_t *rb)
{
	uint32_t c;

	if (!rb)
		return 0;

	pthread_mutex_lock(&rb->mutex);
	c = rb->count;
	pthread_mutex_unlock(&rb->mutex);
	return c;
}
