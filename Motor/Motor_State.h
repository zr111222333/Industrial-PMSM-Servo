#ifndef __MOTOR_STATE_H
#define __MOTOR_STATE_H

#include "main.h"

#define Align_Time_ms       2000U   /* 转子对齐时间 (ms) */
#define Align_Id            1.5f    /* 转子对齐时施加的 d 轴电流 (A) */

typedef enum
{
    motor_control_encoder = 0       /* 纯编码器有感 FOC 控制 */
} Motor_ControlMode;
extern volatile Motor_ControlMode g_motor_control_mode;

typedef enum
{
    motor_state_idle = 0,           /* 停机空闲（功率桥关断，CH4 采样保持） */
    motor_state_current_offset,     /* 电流零偏校准 */
    motor_state_align,              /* d 轴转子对齐 */
    motor_state_encoder_run,        /* 编码器有感 FOC 闭环运行 */
    motor_state_fault               /* 故障锁存 */
} Motor_State;
extern volatile Motor_State g_motor_state;
extern volatile float g_foc_elec_angle; /* 当前输入 FOC 的电角度 */

void Motor_StateInit(void);
void Motor_SetState(Motor_State state);
Motor_State Motor_GetState(void);
uint8_t Motor_SetControlMode(Motor_ControlMode mode);
Motor_ControlMode Motor_GetControlMode(void);
void Motor_StateTask_1ms(void);
void Motor_FastControlISR(void);

#endif
