#ifndef __PMSM_H
#define __PMSM_H

#include "main.h"

/* 旋转方向 */
#define CW     1    /* 顺时针 */
#define CCW    0    /* 逆时针 */

/* 速度环每5ms允许变化2rpm，即400rpm/s；可按机械负载调整 */
#define SPEED_REF_RAMP_STEP_RPM  2.0f

extern volatile float g_motor_speed;
extern volatile float g_speed_ref_rpm;
extern volatile float g_speed_ref_now_rpm;
extern volatile float g_PMSM_Speed_NowUse_rpm;

void Motor_SetSpeedRef(float speed_ref_rpm);
void Motor_SetDirection(uint8_t dir);

#endif
