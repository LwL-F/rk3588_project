/*
 * main.c — RK3588 三目MIPI + MPU6050 多传感器融合应用入口
 *
 * 启动流程：
 *   1. 起3个摄像头采集线程 (cam_capture)，各自独立环形队列 (cam_ringbuf)
 *   2. 起1个IMU采集线程 (imu_capture)，写入 imu_ringbuf
 *   3. 主循环轮询3路 cam_ringbuf：
 *        - 每取到一帧，先做"时间戳融合"(sensor_fusion) 判断运动级别，
 *          若触发抓拍则落盘一张画面（功能2）
 *        - 若该帧来自当前 active 摄像头，做帧差找目标bbox，
 *          喂给 cam_relay 判断是否需要切换 active 摄像头（功能3）
 *
 * 功能1(环形队列智能丢帧)体现在 cam_ringbuf_push 内部逻辑，
 * 主循环不需要显式处理，只需要观察 total_dropped 统计做验证。
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <signal.h>
#include <unistd.h>
#include <time.h>

#include "cam_ringbuf.h"
#include "cam_capture.h"
#include "imu_ringbuf.h"
#include "imu_capture.h"
#include "sensor_fusion.h"
#include "cam_relay.h"

#define CAM_COUNT        3
#define DEFAULT_WIDTH    1280
#define DEFAULT_HEIGHT   720

static volatile bool g_running = true;

static void sigint_handler(int signo)
{
	(void)signo;
	g_running = false;
}

/* 每路上一帧的灰度数据缓存，供 cam_relay 帧差使用；
 * 这里简化为直接拿YUYV的Y分量当灰度，够用于demo */
static uint8_t *g_prev_gray[CAM_COUNT];

static void extract_gray_from_yuyv(const uint8_t *yuyv, int width, int height,
				    uint8_t *gray_out)
{
	int i;
	int pixel_count = width * height;

	/* YUYV格式：每2个像素4字节 Y0 U Y1 V，Y分量在偏移0和2 */
	for (i = 0; i < pixel_count; i++)
		gray_out[i] = yuyv[i * 2];
}

static void log_fusion_result(const fusion_result_t *r)
{
	static const char *level_name[] = { "NONE", "LOW", "MID", "HIGH" };

	printf("[fusion] cam%d frame_ts=%llu imu_ts=%llu diff=%lldns "
	       "matched=%d gyro=%.1fdps level=%s trigger=%d\n",
	       r->sensor_id,
	       (unsigned long long)r->frame_ts_ns,
	       (unsigned long long)r->imu_ts_ns,
	       (long long)r->ts_diff_ns,
	       r->time_matched, r->gyro_magnitude_dps,
	       level_name[r->motion_level], r->trigger_capture);
}

static void save_snapshot(int sensor_id, const frame_ctx_t *frame)
{
	char path[128];
	FILE *fp;

	snprintf(path, sizeof(path), "/tmp/snapshot_cam%d_%lu.yuyv",
		 sensor_id, (unsigned long)frame->frame_seq);

	fp = fopen(path, "wb");
	if (!fp)
		return;

	fwrite(frame->data, 1, frame->size, fp);
	fclose(fp);

	printf("[capture] motion-triggered snapshot saved: %s (%zu bytes)\n",
	       path, frame->size);
}

int main(int argc, char **argv)
{
	cam_ringbuf_t cam_rb[CAM_COUNT];
	cam_capture_ctx_t cam_cap[CAM_COUNT];
	imu_ringbuf_t imu_rb;
	imu_capture_ctx_t imu_cap;
	cam_relay_ctx_t relay;
	int i;
	const char *cam_devs[CAM_COUNT] = { "/dev/video0", "/dev/video1", "/dev/video2" };

	(void)argc;
	(void)argv;

	signal(SIGINT, sigint_handler);
	signal(SIGTERM, sigint_handler);

	/* 陀螺仪量程需要与设备树 gyro-range-dps 一致，此处硬编码500dps，
	 * 生产环境应从 app/config/sensor_fusion.cfg 读取，见 README */
	fusion_set_gyro_range(500);

	/* 初始化3路摄像头环形队列 + 采集线程 */
	for (i = 0; i < CAM_COUNT; i++) {
		if (cam_ringbuf_init(&cam_rb[i]) != 0) {
			fprintf(stderr, "cam_ringbuf_init[%d] failed\n", i);
			return 1;
		}
		if (cam_capture_init(&cam_cap[i], i, cam_devs[i],
				      DEFAULT_WIDTH, DEFAULT_HEIGHT, &cam_rb[i]) != 0) {
			fprintf(stderr, "cam_capture_init[%d] failed\n", i);
			return 1;
		}
		g_prev_gray[i] = malloc((size_t)DEFAULT_WIDTH * DEFAULT_HEIGHT);
		if (cam_capture_start(&cam_cap[i]) != 0) {
			fprintf(stderr, "cam_capture_start[%d] failed, continuing anyway\n", i);
			/* 允许某一路摄像头暂时不在线也能跑通剩余功能演示 */
		}
	}

	/* 初始化IMU环形队列 + 采集线程 */
	imu_ringbuf_init(&imu_rb);
	imu_capture_init(&imu_cap, "/dev/imu0", &imu_rb);
	if (imu_capture_start(&imu_cap) != 0)
		fprintf(stderr, "imu_capture_start failed, motion-fusion feature disabled\n");

	/* 初始化接力切换：标定3个静态重叠区域（示例坐标，
	 * 实际项目需要按真实安装角度和FOV重新量取） */
	cam_relay_init(&relay);
	cam_relay_set_zone(&relay, 0, 0.85f, 0.2f, 1.0f, 0.8f, 0, 1); /* cam0右边缘 -> cam1 */
	cam_relay_set_zone(&relay, 1, 0.85f, 0.2f, 1.0f, 0.8f, 1, 2); /* cam1右边缘 -> cam2 */
	cam_relay_set_zone(&relay, 2, 0.85f, 0.2f, 1.0f, 0.8f, 2, 0); /* cam2右边缘 -> cam0 */

	printf("[main] multisensor app started, active_cam=%d\n",
	       cam_relay_get_active_cam(&relay));

	while (g_running) {
		bool got_any_frame = false;

		for (i = 0; i < CAM_COUNT; i++) {
			frame_ctx_t frame;

			if (cam_ringbuf_pop(&cam_rb[i], &frame, false) != 0)
				continue;

			got_any_frame = true;

			/* 功能2：时间戳融合 + 运动触发 */
			fusion_result_t fr;

			if (fusion_process_frame(&imu_rb, i, frame.timestamp_ns, &fr) == 0) {
				log_fusion_result(&fr);
				if (fr.trigger_capture)
					save_snapshot(i, &frame);
			}

			/* 功能3：仅对当前active摄像头做帧差+接力判断 */
			if (i == cam_relay_get_active_cam(&relay) &&
			    frame.width == DEFAULT_WIDTH && frame.height == DEFAULT_HEIGHT) {
				uint8_t *gray = malloc((size_t)frame.width * frame.height);

				if (gray) {
					relay_bbox_t bbox;

					extract_gray_from_yuyv((const uint8_t *)frame.data,
								frame.width, frame.height, gray);

					relay_frame_diff_bbox(g_prev_gray[i], gray,
							       frame.width, frame.height,
							       25, &bbox);

					if (bbox.valid)
						cam_relay_check_and_switch(&relay, i, &bbox);

					memcpy(g_prev_gray[i], gray,
					       (size_t)frame.width * frame.height);
					free(gray);
				}
			}

			free(frame.data);
		}

		if (!got_any_frame)
			usleep(5 * 1000); /* 避免忙等占满CPU */
	}

	printf("[main] shutting down...\n");

	imu_capture_stop(&imu_cap);
	imu_ringbuf_destroy(&imu_rb);

	for (i = 0; i < CAM_COUNT; i++) {
		cam_capture_stop(&cam_cap[i]);
		printf("[main] cam%d stats: pushed=%llu dropped=%llu\n",
		       i, (unsigned long long)cam_rb[i].total_pushed,
		       (unsigned long long)cam_rb[i].total_dropped);
		cam_ringbuf_destroy(&cam_rb[i]);
		free(g_prev_gray[i]);
	}

	return 0;
}
