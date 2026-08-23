#ifndef __CAM_CAPTURE_H__
#define __CAM_CAPTURE_H__

/*
 * cam_capture.h — 单路摄像头 V4L2 采集线程
 *
 * 用 mmap 方式做 V4L2 采集：REQBUFS -> QUERYBUF/mmap -> QBUF全部入队
 * -> STREAMON -> 循环 DQBUF/处理/QBUF -> STREAMOFF。
 * 每次 DQBUF 拿到一帧后，把数据拷贝一份（因为原V4L2缓冲要立刻还给驱动
 * 才能继续采集），连同 v4l2_buffer.timestamp 转换成的纳秒时间戳，
 * push 进该路的 cam_ringbuf_t。
 */

#include <pthread.h>
#include <stdbool.h>
#include "cam_ringbuf.h"

#define CAM_CAPTURE_V4L2_BUF_COUNT   4

typedef struct {
	int          sensor_id;      /* 0/1/2 */
	const char  *dev_path;       /* /dev/video0 等 */
	int          width;
	int          height;

	cam_ringbuf_t *ringbuf;       /* 该路的输出环形队列 */

	pthread_t    thread;
	volatile bool running;

	/* 内部V4L2状态 */
	int          fd;
	void        *mmap_bufs[CAM_CAPTURE_V4L2_BUF_COUNT];
	size_t       mmap_lens[CAM_CAPTURE_V4L2_BUF_COUNT];
	uint32_t     frame_seq_counter;
} cam_capture_ctx_t;

int  cam_capture_init(cam_capture_ctx_t *ctx, int sensor_id,
		       const char *dev_path, int width, int height,
		       cam_ringbuf_t *ringbuf);
int  cam_capture_start(cam_capture_ctx_t *ctx);
void cam_capture_stop(cam_capture_ctx_t *ctx);

#endif /* __CAM_CAPTURE_H__ */
