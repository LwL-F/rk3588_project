#ifndef __CAM_RELAY_H__
#define __CAM_RELAY_H__

/*
 * cam_relay.h — 功能3：三目视场接力切换（重叠区目标交接）
 *
 * 迁移自 ptz_track_relay.c 的 "接力区域" 思路 + calib_map_interface.h
 * 的坐标映射思路，但做了关键简化：
 *   原系统里3个镜头(枪机/球机广角/球机长焦)安装在同一个云台上会转动，
 *   接力区域随云台角度实时变化，需要用 AI_MAP_SensorMapping 做角度相关的
 *   动态坐标映射。
 *   本项目里3路摄像头是固定安装、朝向不同方向，视场重叠区域是静态的，
 *   只需要一次性标定（离线量出每两个相邻镜头视场的重叠矩形百分比坐标），
 *   运行时直接查表判断目标落入哪个重叠区，不需要实时坐标变换计算。
 *
 * 简单帧差法找移动目标bbox，判断其中心点是否落入某个重叠区域，
 * 若落入且该区域对应的"下一路"摄像头当前不是active，则切换。
 */

#include <stdint.h>
#include <stdbool.h>
#include <time.h>

#define RELAY_CAM_NUM   3

/* 重叠区域矩形，坐标为归一化百分比 [0,1]，与 ptz_track_relay.c 里
 * PTZ_PRIVACY_RECT_ATTR_S 的 start/end_percent_x/y 命名风格一致 */
typedef struct {
	float start_percent_x;
	float start_percent_y;
	float end_percent_x;
	float end_percent_y;
	int   from_cam_id;   /* 目标从这一路摄像头视场移出 */
	int   to_cam_id;     /* 目标将进入这一路摄像头视场 */
	bool  is_valid;
} relay_zone_t;

/* 简单目标框，归一化坐标 */
typedef struct {
	float x1, y1, x2, y2;
	bool  valid;
} relay_bbox_t;

typedef struct {
	relay_zone_t zones[RELAY_CAM_NUM]; /* cam0->cam1, cam1->cam2, cam2->cam0 三个接力区 */
	int          active_cam_id;
	struct timespec last_switch_time;
	/* 限频：两次切换间至少间隔此毫秒数，对应 Ptz_CheckReportTime 的思路 */
	int          switch_min_interval_ms;
} cam_relay_ctx_t;

void cam_relay_init(cam_relay_ctx_t *ctx);

/*
 * 设置一个接力区域标定值（离线标定阶段调用，或从配置文件加载）。
 * zone_index: 0/1/2 分别对应 cam0->1, cam1->2, cam2->0
 */
void cam_relay_set_zone(cam_relay_ctx_t *ctx, int zone_index,
			 float sx, float sy, float ex, float ey,
			 int from_cam, int to_cam);

/*
 * 每次某一路摄像头检测到移动目标bbox时调用。
 * 若bbox落入某个"从当前active摄像头出发"的接力区域，且限频允许，
 * 则切换 active_cam_id 并返回 true；否则返回 false。
 */
bool cam_relay_check_and_switch(cam_relay_ctx_t *ctx, int cam_id,
				 const relay_bbox_t *bbox);

int cam_relay_get_active_cam(cam_relay_ctx_t *ctx);

/*
 * 极简帧差法：对比前后两帧灰度数据，找出变化最大的区域bbox。
 * gray_prev/gray_cur: 灰度图数据，长度 width*height。
 * 阈值 diff_thresh 越大越不敏感。找不到显著变化返回 bbox->valid=false。
 */
void relay_frame_diff_bbox(const uint8_t *gray_prev, const uint8_t *gray_cur,
			    int width, int height, int diff_thresh,
			    relay_bbox_t *bbox);

#endif /* __CAM_RELAY_H__ */
