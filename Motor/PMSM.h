#ifndef __PMSM_H
#define __PMSM_H

#include "main.h"

/* 旋转方向 */
#define CW     1    /* 顺时针 */
#define CCW    0    /* 逆时针 */

/* 速度环每1ms允许变化0.4rpm，即400rpm/s；可按机械负载调整 ，防加减速猛冲*/
#define SPEED_REF_RAMP_STEP_RPM  0.4f

extern volatile float g_motor_speed;
extern volatile float g_speed_ref_rpm;
extern volatile float g_speed_ref_now_rpm;
extern volatile float g_PMSM_Speed_NowUse_rpm;

void Motor_SetSpeedRef(float speed_ref_rpm);
void Motor_SetDirection(uint8_t dir);

#endif
