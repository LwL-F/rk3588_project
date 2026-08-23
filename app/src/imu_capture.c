#include "imu_capture.h"
#include <stdio.h>
#include <string.h>
#include <fcntl.h>
#include <unistd.h>
#include <errno.h>
#include <poll.h>

/*
 * 内核 mpu6050_ts.c 里的 struct imu_sample 布局：
 *   accel_x/y/z, gyro_x/y/z, temp (均 int16_t) + timestamp_ns (uint64_t)
 * 与 imu_ringbuf.h 里的 imu_sample_t 字段顺序、类型完全一致，
 * 可以直接 read() 到同类型缓冲区，不需要额外反序列化。
 */
#define IMU_READ_BATCH   16

int imu_capture_init(imu_capture_ctx_t *ctx, const char *dev_path,
		      imu_ringbuf_t *ringbuf)
{
	if (!ctx || !dev_path || !ringbuf)
		return -1;

	memset(ctx, 0, sizeof(*ctx));
	ctx->dev_path = dev_path;
	ctx->ringbuf = ringbuf;
	ctx->fd = -1;
	return 0;
}

static void *imu_capture_thread_fn(void *arg)
{
	imu_capture_ctx_t *ctx = (imu_capture_ctx_t *)arg;
	imu_sample_t buf[IMU_READ_BATCH];
	struct pollfd pfd;

	pfd.fd = ctx->fd;
	pfd.events = POLLIN;

	while (ctx->running) {
		ssize_t n;
		int ret;

		ret = poll(&pfd, 1, 200);
		if (ret <= 0)
			continue;

		n = read(ctx->fd, buf, sizeof(buf));
		if (n <= 0) {
			if (n < 0 && errno != EAGAIN)
				fprintf(stderr, "[imu] read failed: %s\n", strerror(errno));
			continue;
		}

		{
			int count = (int)(n / (ssize_t)sizeof(imu_sample_t));
			int i;

			for (i = 0; i < count; i++)
				imu_ringbuf_push(ctx->ringbuf, &buf[i]);
		}
	}

	return NULL;
}

int imu_capture_start(imu_capture_ctx_t *ctx)
{
	if (!ctx)
		return -1;

	ctx->fd = open(ctx->dev_path, O_RDONLY | O_NONBLOCK);
	if (ctx->fd < 0) {
		fprintf(stderr, "[imu] open %s failed: %s\n",
			ctx->dev_path, strerror(errno));
		return -1;
	}

	ctx->running = true;
	if (pthread_create(&ctx->thread, NULL, imu_capture_thread_fn, ctx) != 0) {
		fprintf(stderr, "[imu] pthread_create failed\n");
		ctx->running = false;
		close(ctx->fd);
		ctx->fd = -1;
		return -1;
	}

	return 0;
}

void imu_capture_stop(imu_capture_ctx_t *ctx)
{
	if (!ctx || !ctx->running)
		return;

	ctx->running = false;
	pthread_join(ctx->thread, NULL);

	if (ctx->fd >= 0) {
		close(ctx->fd);
		ctx->fd = -1;
	}
}
