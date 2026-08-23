#include "cam_relay.h"
#include <string.h>
#include <stdio.h>

void cam_relay_init(cam_relay_ctx_t *ctx)
{
	if (!ctx)
		return;

	memset(ctx, 0, sizeof(*ctx));
	ctx->active_cam_id = 0;
	/* 对应 PTZ_TRACK_RELAY_REPORT_INT_TIME 的限频思路，
	 * 防止目标在接力区边缘抖动导致来回切换 */
	ctx->switch_min_interval_ms = 500;
}

void cam_relay_set_zone(cam_relay_ctx_t *ctx, int zone_index,
			 float sx, float sy, float ex, float ey,
			 int from_cam, int to_cam)
{
	relay_zone_t *z;

	if (!ctx || zone_index < 0 || zone_index >= RELAY_CAM_NUM)
		return;

	z = &ctx->zones[zone_index];

	/* 接力区范围扩大5%，对应 ptz_track_relay.c 里同样的处理，
	 * 避免目标刚好卡在标定边界附近反复判定 */
	float w = ex - sx;
	float h = ey - sy;

	z->start_percent_x = sx - w * 0.05f;
	z->start_percent_y = sy - h * 0.05f;
	z->end_percent_x   = ex + w * 0.05f;
	z->end_percent_y   = ey + h * 0.05f;

	if (z->start_percent_x < 0.0f) z->start_percent_x = 0.0f;
	if (z->start_percent_y < 0.0f) z->start_percent_y = 0.0f;
	if (z->end_percent_x > 1.0f) z->end_percent_x = 1.0f;
	if (z->end_percent_y > 1.0f) z->end_percent_y = 1.0f;

	z->from_cam_id = from_cam;
	z->to_cam_id = to_cam;
	z->is_valid = true;
}

static bool bbox_overlaps_zone(const relay_bbox_t *bbox, const relay_zone_t *z)
{
	/* 只要目标框与接力区域有重合即认为落入，与
	 * Ptz_CheckObjEnterRelayArea 的判断逻辑一致 */
	return bbox->x2 > z->start_percent_x && z->end_percent_x > bbox->x1 &&
	       bbox->y2 > z->start_percent_y && z->end_percent_y > bbox->y1;
}

static int64_t timespec_diff_ms(const struct timespec *a, const struct timespec *b)
{
	int64_t sec_diff = (int64_t)a->tv_sec - (int64_t)b->tv_sec;
	int64_t nsec_diff = (int64_t)a->tv_nsec - (int64_t)b->tv_nsec;

	return sec_diff * 1000 + nsec_diff / 1000000;
}

bool cam_relay_check_and_switch(cam_relay_ctx_t *ctx, int cam_id,
				 const relay_bbox_t *bbox)
{
	int i;
	struct timespec now;

	if (!ctx || !bbox || !bbox->valid)
		return false;

	/* 只关心"当前活跃摄像头"检测到的目标是否进入了接力区，
	 * 非活跃摄像头的画面暂不参与判断（简化逻辑，够用即可） */
	if (cam_id != ctx->active_cam_id)
		return false;

	clock_gettime(CLOCK_MONOTONIC, &now);

	for (i = 0; i < RELAY_CAM_NUM; i++) {
		relay_zone_t *z = &ctx->zones[i];

		if (!z->is_valid || z->from_cam_id != cam_id)
			continue;

		if (!bbox_overlaps_zone(bbox, z))
			continue;

		/* 限频检查：距上次切换时间太短则忽略，防止抖动反复触发切换 */
		if (ctx->last_switch_time.tv_sec != 0 || ctx->last_switch_time.tv_nsec != 0) {
			int64_t elapsed_ms = timespec_diff_ms(&now, &ctx->last_switch_time);

			if (elapsed_ms < ctx->switch_min_interval_ms)
				return false;
		}

		printf("[cam_relay] switch active_cam %d -> %d "
		       "(bbox=%.2f,%.2f,%.2f,%.2f zone=%.2f,%.2f,%.2f,%.2f)\n",
		       ctx->active_cam_id, z->to_cam_id,
		       bbox->x1, bbox->y1, bbox->x2, bbox->y2,
		       z->start_percent_x, z->start_percent_y,
		       z->end_percent_x, z->end_percent_y);

		ctx->active_cam_id = z->to_cam_id;
		ctx->last_switch_time = now;
		return true;
	}

	return false;
}

int cam_relay_get_active_cam(cam_relay_ctx_t *ctx)
{
	if (!ctx)
		return -1;
	return ctx->active_cam_id;
}

void relay_frame_diff_bbox(const uint8_t *gray_prev, const uint8_t *gray_cur,
			    int width, int height, int diff_thresh,
			    relay_bbox_t *bbox)
{
	int x, y;
	int min_x = width, min_y = height, max_x = -1, max_y = -1;

	if (!bbox)
		return;

	bbox->valid = false;

	if (!gray_prev || !gray_cur || width <= 0 || height <= 0)
		return;

	/* 极简全图逐像素帧差，找变化区域的外接矩形。
	 * 生产环境应做降采样/形态学处理，这里保持"能跑起来"的最小实现 */
	for (y = 0; y < height; y++) {
		for (x = 0; x < width; x++) {
			int idx = y * width + x;
			int diff = gray_cur[idx] - gray_prev[idx];

			if (diff < 0)
				diff = -diff;

			if (diff > diff_thresh) {
				if (x < min_x) min_x = x;
				if (y < min_y) min_y = y;
				if (x > max_x) max_x = x;
				if (y > max_y) max_y = y;
			}
		}
	}

	if (max_x < 0 || max_y < 0)
		return; /* 没有显著变化区域 */

	bbox->x1 = (float)min_x / width;
	bbox->y1 = (float)min_y / height;
	bbox->x2 = (float)max_x / width;
	bbox->y2 = (float)max_y / height;
	bbox->valid = true;
}
