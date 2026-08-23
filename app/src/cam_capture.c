#include "cam_capture.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <fcntl.h>
#include <unistd.h>
#include <errno.h>
#include <poll.h>
#include <sys/mman.h>
#include <sys/ioctl.h>
#include <linux/videodev2.h>
#include <time.h>

int cam_capture_init(cam_capture_ctx_t *ctx, int sensor_id,
		      const char *dev_path, int width, int height,
		      cam_ringbuf_t *ringbuf)
{
	if (!ctx || !dev_path || !ringbuf)
		return -1;

	memset(ctx, 0, sizeof(*ctx));
	ctx->sensor_id = sensor_id;
	ctx->dev_path = dev_path;
	ctx->width = width;
	ctx->height = height;
	ctx->ringbuf = ringbuf;
	ctx->fd = -1;
	return 0;
}

static int v4l2_setup(cam_capture_ctx_t *ctx)
{
	struct v4l2_format fmt;
	struct v4l2_requestbuffers req;
	int i;

	ctx->fd = open(ctx->dev_path, O_RDWR | O_NONBLOCK);
	if (ctx->fd < 0) {
		fprintf(stderr, "[cam%d] open %s failed: %s\n",
			ctx->sensor_id, ctx->dev_path, strerror(errno));
		return -1;
	}

	memset(&fmt, 0, sizeof(fmt));
	fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	fmt.fmt.pix.width = ctx->width;
	fmt.fmt.pix.height = ctx->height;
	/* YUYV 演示用，实际项目里常见 NV12/RAW10，取决于 rkisp 输出格式配置 */
	fmt.fmt.pix.pixelformat = V4L2_PIX_FMT_YUYV;
	fmt.fmt.pix.field = V4L2_FIELD_NONE;

	if (ioctl(ctx->fd, VIDIOC_S_FMT, &fmt) < 0) {
		fprintf(stderr, "[cam%d] VIDIOC_S_FMT failed: %s\n",
			ctx->sensor_id, strerror(errno));
		goto err_close;
	}

	memset(&req, 0, sizeof(req));
	req.count = CAM_CAPTURE_V4L2_BUF_COUNT;
	req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	req.memory = V4L2_MEMORY_MMAP;

	if (ioctl(ctx->fd, VIDIOC_REQBUFS, &req) < 0) {
		fprintf(stderr, "[cam%d] VIDIOC_REQBUFS failed: %s\n",
			ctx->sensor_id, strerror(errno));
		goto err_close;
	}

	for (i = 0; i < (int)req.count && i < CAM_CAPTURE_V4L2_BUF_COUNT; i++) {
		struct v4l2_buffer buf;

		memset(&buf, 0, sizeof(buf));
		buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
		buf.memory = V4L2_MEMORY_MMAP;
		buf.index = i;

		if (ioctl(ctx->fd, VIDIOC_QUERYBUF, &buf) < 0) {
			fprintf(stderr, "[cam%d] VIDIOC_QUERYBUF[%d] failed: %s\n",
				ctx->sensor_id, i, strerror(errno));
			goto err_close;
		}

		ctx->mmap_lens[i] = buf.length;
		ctx->mmap_bufs[i] = mmap(NULL, buf.length, PROT_READ | PROT_WRITE,
					  MAP_SHARED, ctx->fd, buf.m.offset);
		if (ctx->mmap_bufs[i] == MAP_FAILED) {
			fprintf(stderr, "[cam%d] mmap[%d] failed: %s\n",
				ctx->sensor_id, i, strerror(errno));
			goto err_close;
		}

		if (ioctl(ctx->fd, VIDIOC_QBUF, &buf) < 0) {
			fprintf(stderr, "[cam%d] VIDIOC_QBUF[%d] failed: %s\n",
				ctx->sensor_id, i, strerror(errno));
			goto err_close;
		}
	}

	{
		int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;

		if (ioctl(ctx->fd, VIDIOC_STREAMON, &type) < 0) {
			fprintf(stderr, "[cam%d] VIDIOC_STREAMON failed: %s\n",
				ctx->sensor_id, strerror(errno));
			goto err_close;
		}
	}

	return 0;

err_close:
	close(ctx->fd);
	ctx->fd = -1;
	return -1;
}

static uint64_t v4l2_timeval_to_ns(const struct timeval *tv)
{
	return (uint64_t)tv->tv_sec * 1000000000ULL + (uint64_t)tv->tv_usec * 1000ULL;
}

static void *cam_capture_thread_fn(void *arg)
{
	cam_capture_ctx_t *ctx = (cam_capture_ctx_t *)arg;
	struct pollfd pfd;

	pfd.fd = ctx->fd;
	pfd.events = POLLIN;

	while (ctx->running) {
		struct v4l2_buffer buf;
		frame_ctx_t frame;
		int ret;

		ret = poll(&pfd, 1, 200 /* ms超时，方便running置false后能退出 */);
		if (ret <= 0)
			continue;

		memset(&buf, 0, sizeof(buf));
		buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
		buf.memory = V4L2_MEMORY_MMAP;

		if (ioctl(ctx->fd, VIDIOC_DQBUF, &buf) < 0) {
			if (errno != EAGAIN)
				fprintf(stderr, "[cam%d] VIDIOC_DQBUF failed: %s\n",
					ctx->sensor_id, strerror(errno));
			continue;
		}

		memset(&frame, 0, sizeof(frame));
		frame.size = buf.bytesused;
		frame.data = malloc(frame.size);
		if (frame.data)
			memcpy(frame.data, ctx->mmap_bufs[buf.index], frame.size);

		frame.timestamp_ns = v4l2_timeval_to_ns(&buf.timestamp);
		frame.frame_seq = ctx->frame_seq_counter++;
		frame.sensor_id = ctx->sensor_id;
		frame.width = ctx->width;
		frame.height = ctx->height;

		cam_ringbuf_push(ctx->ringbuf, &frame);

		if (ioctl(ctx->fd, VIDIOC_QBUF, &buf) < 0)
			fprintf(stderr, "[cam%d] re-QBUF failed: %s\n",
				ctx->sensor_id, strerror(errno));
	}

	return NULL;
}

int cam_capture_start(cam_capture_ctx_t *ctx)
{
	if (!ctx)
		return -1;

	if (v4l2_setup(ctx) != 0)
		return -1;

	ctx->running = true;
	if (pthread_create(&ctx->thread, NULL, cam_capture_thread_fn, ctx) != 0) {
		fprintf(stderr, "[cam%d] pthread_create failed\n", ctx->sensor_id);
		ctx->running = false;
		close(ctx->fd);
		ctx->fd = -1;
		return -1;
	}

	return 0;
}

void cam_capture_stop(cam_capture_ctx_t *ctx)
{
	int i;
	int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;

	if (!ctx || !ctx->running)
		return;

	ctx->running = false;
	pthread_join(ctx->thread, NULL);

	if (ctx->fd >= 0) {
		ioctl(ctx->fd, VIDIOC_STREAMOFF, &type);
		for (i = 0; i < CAM_CAPTURE_V4L2_BUF_COUNT; i++) {
			if (ctx->mmap_bufs[i])
				munmap(ctx->mmap_bufs[i], ctx->mmap_lens[i]);
		}
		close(ctx->fd);
		ctx->fd = -1;
	}
}
