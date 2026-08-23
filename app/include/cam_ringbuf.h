#ifndef __CAM_RINGBUF_H__
#define __CAM_RINGBUF_H__

/*
 * cam_ringbuf.h — 单路摄像头帧环形队列
 *
 * 迁移自 platform2_ai/ai_eufy/ai_biz/ai_sourcedata_deal/ai_sourcedata_queue.c
 * 的设计：固定大小数组 + head/tail 索引 + mutex/cond，单生产者(采集线程)
 * 单消费者(融合/接力线程)模型。
 *
 * 核心策略（功能1：智能丢帧保鲜）：
 *   队列满时，push 不阻塞、不覆盖，而是先丢弃最老的一帧腾出空间再放入新帧，
 *   保证消费者永远能拿到最新画面，而不是排队等待处理过时的旧帧。
 *   对应原代码 ai_sourcedataWaitOrClearBufferByChannelIdDmcImpl 的
 *   "max_clear = count - 1" 逻辑。
 */

#include <stdint.h>
#include <stddef.h>
#include <pthread.h>
#include <stdbool.h>

#define CAM_RINGBUF_CAPACITY   4   /* 每路相机保留的最大帧数，够用即可，无需很大 */

typedef struct {
	void     *data;          /* 帧数据指针（malloc出来的YUV/RGB缓冲） */
	size_t    size;          /* 帧数据大小 */
	uint64_t  timestamp_ns;  /* CLOCK_MONOTONIC 时间戳，来自 v4l2_buffer.timestamp */
	uint32_t  frame_seq;     /* 帧序列号，用于检测丢帧/乱序 */
	int       sensor_id;     /* 0/1/2，标识来自哪一路摄像头 */
	int       width;
	int       height;
} frame_ctx_t;

typedef struct {
	frame_ctx_t slots[CAM_RINGBUF_CAPACITY];
	uint32_t    head;         /* 下一个要pop的位置 */
	uint32_t    tail;         /* 下一个要push的位置 */
	uint32_t    count;        /* 当前已用帧数 */
	pthread_mutex_t mutex;
	pthread_cond_t  cond;

	/* 统计信息，方便验证"丢旧留新"策略是否生效 */
	uint64_t    total_pushed;
	uint64_t    total_dropped;
} cam_ringbuf_t;

/* 初始化/销毁 */
int  cam_ringbuf_init(cam_ringbuf_t *rb);
void cam_ringbuf_destroy(cam_ringbuf_t *rb);

/*
 * 推入一帧。若队列已满，内部会先释放最老一帧的 data 并丢弃它，
 * 再把新帧放入队尾——这就是"智能丢帧保鲜"策略。
 * 返回 0 成功；不会因为队满而失败。
 */
int cam_ringbuf_push(cam_ringbuf_t *rb, const frame_ctx_t *frame);

/*
 * 取出最老的一帧（FIFO顺序）。若队列为空且 block=true，会阻塞等待；
 * block=false 时队空直接返回 -1（非阻塞轮询用）。
 * 调用者取得 frame 后负责 free(frame->data)。
 */
int cam_ringbuf_pop(cam_ringbuf_t *rb, frame_ctx_t *frame, bool block);

/* 仅查看队列深度，不出队，用于日志/统计 */
uint32_t cam_ringbuf_count(cam_ringbuf_t *rb);

#endif /* __CAM_RINGBUF_H__ */
