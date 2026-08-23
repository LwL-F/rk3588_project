#ifndef __SENSOR_FUSION_H__
#define __SENSOR_FUSION_H__

/*
 * sensor_fusion.h — 功能2：IMU-摄像头时间戳对齐 + 运动触发抓拍
 *
 * 迁移自 ptz_radar_ai_fusion.c 的"时间窗+置信度打分"思路：
 * 原系统里雷达和AI检测是两个独立异步事件源，通过 150ms 时间窗
 * + 空间距离评分做匹配确认。
 *
 * 在本项目里，IMU和摄像头同源同板，时间基完全一致，不需要那么宽的
 * 容差窗口（用 FUSION_TIME_WINDOW_NS 描述，量级是几毫秒到十几毫秒），
 * 但整体"时间窗匹配 + 阈值/置信度分级"的结构原样保留。
 */

#include <stdint.h>
#include <stdbool.h>
#include "cam_ringbuf.h"
#include "imu_ringbuf.h"

/* 时间窗容差：IMU样本与摄像头帧的时间差在此范围内才认为"同时刻" */
#define FUSION_TIME_WINDOW_NS   (15 * 1000 * 1000ULL)   /* 15ms */

/* 运动幅值分级阈值，单位 dps（度/秒），对应 MPU6050 陀螺仪原始量程配置 */
#define FUSION_GYRO_THRESH_LOW_DPS     50.0
#define FUSION_GYRO_THRESH_MID_DPS     150.0
#define FUSION_GYRO_THRESH_HIGH_DPS    300.0

typedef enum {
	FUSION_MOTION_NONE = 0,   /* 静止 */
	FUSION_MOTION_LOW,        /* 轻微运动 */
	FUSION_MOTION_MID,        /* 中等运动 */
	FUSION_MOTION_HIGH,       /* 剧烈运动，触发抓拍/录像 */
} fusion_motion_level_t;

typedef struct {
	int      sensor_id;
	uint64_t frame_ts_ns;
	uint64_t imu_ts_ns;
	int64_t  ts_diff_ns;         /* 实际匹配到的时间差 */
	bool     time_matched;       /* 时间差是否落在容差窗口内 */
	double   gyro_magnitude_dps; /* sqrt(gx^2+gy^2+gz^2) */
	fusion_motion_level_t motion_level;
	bool     trigger_capture;    /* 是否应该触发抓拍/录像 */
} fusion_result_t;

/*
 * 陀螺仪量程配置，需要与设备树 gyro-range-dps 一致，用于把原始16位值
 * 转换为 dps 物理量。
 */
void fusion_set_gyro_range(uint32_t range_dps);

/*
 * 核心融合函数：给定一个摄像头帧的时间戳，去 imu_rb 里找最近的IMU样本，
 * 计算陀螺仪运动幅值，输出分级结果和是否应该触发抓拍。
 */
int fusion_process_frame(imu_ringbuf_t *imu_rb, int sensor_id,
			  uint64_t frame_ts_ns, fusion_result_t *result);

#endif /* __SENSOR_FUSION_H__ */
