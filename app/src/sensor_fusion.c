#include "sensor_fusion.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

/* MPU6050 陀螺仪 LSB 灵敏度表（LSB/dps），与 fs_sel 一一对应，
 * 参照 datasheet：250dps->131, 500dps->65.5, 1000dps->32.8, 2000dps->16.4 */
static double s_gyro_lsb_sensitivity = 65.5; /* 默认对应500dps量程 */

void fusion_set_gyro_range(uint32_t range_dps)
{
	if (range_dps <= 250)
		s_gyro_lsb_sensitivity = 131.0;
	else if (range_dps <= 500)
		s_gyro_lsb_sensitivity = 65.5;
	else if (range_dps <= 1000)
		s_gyro_lsb_sensitivity = 32.8;
	else
		s_gyro_lsb_sensitivity = 16.4;
}

static fusion_motion_level_t classify_motion(double gyro_dps)
{
	if (gyro_dps >= FUSION_GYRO_THRESH_HIGH_DPS)
		return FUSION_MOTION_HIGH;
	if (gyro_dps >= FUSION_GYRO_THRESH_MID_DPS)
		return FUSION_MOTION_MID;
	if (gyro_dps >= FUSION_GYRO_THRESH_LOW_DPS)
		return FUSION_MOTION_LOW;
	return FUSION_MOTION_NONE;
}

int fusion_process_frame(imu_ringbuf_t *imu_rb, int sensor_id,
			  uint64_t frame_ts_ns, fusion_result_t *result)
{
	imu_sample_t sample;
	int64_t diff_ns;
	double gx_dps, gy_dps, gz_dps;

	if (!imu_rb || !result)
		return -1;

	memset(result, 0, sizeof(*result));
	result->sensor_id = sensor_id;
	result->frame_ts_ns = frame_ts_ns;

	if (imu_ringbuf_find_nearest(imu_rb, frame_ts_ns, &sample, &diff_ns) != 0) {
		/* IMU还没有任何样本，无法融合，按静止处理但标记未匹配 */
		result->time_matched = false;
		result->motion_level = FUSION_MOTION_NONE;
		return -1;
	}

	result->imu_ts_ns = sample.timestamp_ns;
	result->ts_diff_ns = diff_ns;
	/* 时间窗判定：对应原系统 ptz_radar_ai_fusion.c 里
	 * "time_diff <= PTZ_RADAR_AI_DELAY_MS" 的思路，
	 * 只是这里量级从150ms缩小到15ms，因为同板同源时钟不需要那么宽容差 */
	result->time_matched = (diff_ns < 0 ? -diff_ns : diff_ns) <=
			       (int64_t)FUSION_TIME_WINDOW_NS;

	gx_dps = sample.gyro_x / s_gyro_lsb_sensitivity;
	gy_dps = sample.gyro_y / s_gyro_lsb_sensitivity;
	gz_dps = sample.gyro_z / s_gyro_lsb_sensitivity;

	result->gyro_magnitude_dps = sqrt(gx_dps * gx_dps +
					   gy_dps * gy_dps +
					   gz_dps * gz_dps);
	result->motion_level = classify_motion(result->gyro_magnitude_dps);

	/* 只有时间对齐成功 且 运动级别达到HIGH，才触发抓拍/录像，
	 * 避免用时间上不匹配的IMU样本误判摄像头画面处于剧烈运动 */
	result->trigger_capture = result->time_matched &&
				   (result->motion_level == FUSION_MOTION_HIGH);

	return 0;
}
