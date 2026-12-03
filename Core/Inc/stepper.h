/**
  ******************************************************************************
  * @file    stepper.h
  * @brief   4 路 42 步进电机驱动层(PWM 脉冲 + DIR + 脉冲计数)
  *          GONGCHUANG / STM32F405RGT6
  * ----------------------------------------------------------------------------
  * 硬件映射(全部由 CubeMX 的 MX_TIMx_Init 配好 PWM + GPIO):
  *   M1 左前 LF: PUL=PA5  (TIM2_CH1)   DIR=PB1
  *   M2 右前 RF: PUL=PA6  (TIM3_CH1)   DIR=PC4
  *   M3 左后 LB: PUL=PB14 (TIM12_CH1)  DIR=PC5
  *   M4 右后 RB: PUL=PA2  (TIM9_CH1)   DIR=PC0
  *
  * 四个定时器统一到 1MHz 计数基准:
  *   TIM2/TIM3/TIM12 (APB1, 定时器时钟 84MHz)  -> PSC = 83
  *   TIM9            (APB2, 定时器时钟 168MHz) -> PSC = 167
  *
  * 中断向量(四路都在 stepper.c 里实现, 启动文件里是 [WEAK]):
  *   M1 TIM2  -> TIM2_IRQHandler
  *   M2 TIM3  -> TIM3_IRQHandler
  *   M3 TIM12 -> TIM8_BRK_TIM12_IRQHandler     <<< 不是 TIM12_IRQn
  *   M4 TIM9  -> TIM1_BRK_TIM9_IRQHandler      <<< 不是 TIM9_IRQn
  *   NVIC 由 Stepper_Init() 用代码打开, 不依赖 CubeMX 是否勾选
  *
  * 本板四个电机都用通用定时器, 没有高级定时器 -> 不需要 MOE
  * 通道一次性常开(直接写 CCxE + CEN), 运行期只改 ARR/CCR/DIR
  * 软停 = CCR 写 0(预装载, 当前脉冲完整输出后才生效, 不丢步)
  *
  * 本层只做 轮速->步频->脉冲, 不做任何轨迹规划。
  ******************************************************************************
  */
#ifndef __STEPPER_H
#define __STEPPER_H

#include <stdint.h>
#include <stdbool.h>
#include "tim.h"
#include "mecanum.h"

#define STEPPER_M1   0
#define STEPPER_M2   1
#define STEPPER_M3   2
#define STEPPER_M4   3
#define STEPPER_NUM  4

#define STEPPER_TIMER_FREQ_HZ    1000000UL

#define STEPPER_MIN_STEP_S          16.0f
#define STEPPER_MAX_STEP_S        9000.0f    /* 600mm/s 约 8149 步/s, 留余量 */
#define STEPPER_MAX_DELTA_STEP_S   250.0f

typedef struct {
    float    cmd[STEPPER_NUM];
    int32_t  steps[STEPPER_NUM];
    uint16_t psc[STEPPER_NUM];
    uint16_t arr[STEPPER_NUM];
    uint16_t ccr[STEPPER_NUM];
    uint16_t cnt[STEPPER_NUM];
    uint8_t  cen[STEPPER_NUM];
    uint8_t  ccxe[STEPPER_NUM];
    uint8_t  ch_state[STEPPER_NUM];
    uint8_t  clk_en[STEPPER_NUM];
    uint8_t  pin_mode[STEPPER_NUM];
    uint8_t  pin_af[STEPPER_NUM];
    uint32_t inst[STEPPER_NUM];
    uint32_t softstop[STEPPER_NUM];
    int8_t   dir[STEPPER_NUM];
} Stepper_Dbg;

extern Stepper_Dbg g_stepper_dbg;

void    Stepper_RefreshDbg(void);
void    Stepper_Init(void);
void    Stepper_SetSpeed(uint8_t id, float step_s);
void    Stepper_SetWheelSpeed(uint8_t id, float mm_s);
void    Stepper_SetWheelSpeedAll(const float mm_s[STEPPER_NUM]);
void    Stepper_StopAll(void);
void    Stepper_Brake(uint8_t id);
int32_t Stepper_GetSteps(uint8_t id);
void    Stepper_GetStepsAll(int32_t steps[STEPPER_NUM]);

#endif /* __STEPPER_H */
