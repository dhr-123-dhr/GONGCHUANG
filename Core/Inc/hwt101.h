/**
  ******************************************************************************
  * @file    hwt101.h
  * @brief   HWT101CT 高精度航向角传感器驱动(USART3, 中断接收)
  * ----------------------------------------------------------------------------
  * 硬件:
  *   USART3:  PB10 = TX(发给传感器的指令),  PB11 = RX(传感器主动回传)
  *   115200 8N1, 传感器 200 Hz 主动回传(需先用官方上位机配好)
  * 协议(WIT 标准, 固定 11 字节帧):
  *   0x55 | TYPE | D1L D1H | D2L D2H | D3L D3H | D4L D4H | SUM
  *   TYPE=0x53 角度 : D3 = Yaw,  Yaw = raw/32768*180   (+-180 度, 逆时针为正)
  *   TYPE=0x52 角速度: D3 = Wz(校准后), Wz = raw/32768*2000 (度/s)
  *   SUM = 前 10 字节之和的低 8 位
  * 写指令(5 字节): 0xFF 0xAA ADDR DATAL DATAH
  *   所有设置: 先解锁 FF AA 69 88 B5, 再写, 再保存 FF AA 00 00 00
  * 本驱动策略:
  *   1) 上电先等一帧(确认波特率/频率配对), 再 解锁 -> CALIYAW=0 -> 500ms (不保存)
  *   2) HWT101 有掉电保护, 上电 yaw 是上次断电时的值, 所以每次上电必须归零
  *   3) 丢帧保持上次角度; 单帧突变 >30 度丢弃(先按 ±180 环绕归一, 跨零不误判); 连续 200ms 无合法帧 -> 离线
  *   4) 手动零偏(FF AA A6 01/04)由上层按需调用: 静止时开始, 运动前结束
  ******************************************************************************
  */
#ifndef __HWT101_H
#define __HWT101_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdint.h>
#include <stdbool.h>

/* ---- 协议常量 ---- */
#define HWT101_HDR               0x55u
#define HWT101_TYPE_GYRO         0x52u
#define HWT101_TYPE_ANGLE        0x53u
#define HWT101_FRAME_LEN         11u

/* ---- 保护参数 ---- */
#define HWT101_FRAME_TIMEOUT_MS  30u     /* 半帧超过这么久没新字节 -> 复位状态机 */
#define HWT101_OFFLINE_MS       200u     /* 连续这么久没有合法帧 -> 判离线 */
#define HWT101_JUMP_DEG          30.0f   /* 单帧角度突变上限(超过就丢掉这一帧) */

/* ---- 寄存器地址 ---- */
#define HWT101_REG_SAVE          0x00u   /* 保存(0x0000) / 重启(0x00FF) */
#define HWT101_REG_KEY           0x69u   /* 解锁 */
#define HWT101_REG_CALIYAW       0x76u   /* Z 轴归零 / 设定角度 */
#define HWT101_REG_MANUALCALI    0xA6u   /* 手动获取零偏 */

/* ---- 寄存器写入值 ---- */
#define HWT101_KEY_UNLOCK        0xB588u
#define HWT101_CALI_ENTER        0x0001u /* 进入获取零偏(必须完全静止) */
#define HWT101_CALI_EXIT         0x0004u /* 退出获取零偏(电机转动前) */

/* ---- 对外接口 ---- */
void  HWT101_Init(UART_HandleTypeDef *huart);   /* 开中断接收 + 等首帧 + 归零(阻塞约 1s) */
void  HWT101_OnRxByte(uint8_t b);               /* 接收中断里逐字节喂入 */
void  HWT101_Tick(void);                        /* 1ms 调用: 半帧超时 + 离线判定 */

void  HWT101_BiasStart(void);                   /* 静止后: 进入手动获取零偏 */
void  HWT101_BiasEnd(void);                     /* 运动前: 退出手动获取零偏 */
void  HWT101_StartScreenRx(void);             /* 启动串口屏(UART4)的单字节中断接收 */
void  HWT101_SendCmd(uint8_t reg, uint16_t val);/* 底层: FF AA reg L H */

float HWT101_GetYaw(void);                      /* 航向角(度, +-180, 逆时针为正) */
float HWT101_GetYawRate(void);                  /* 角速度(度/s, 来自 0x52 帧) */
bool  HWT101_IsOnline(void);                    /* 200ms 内有合法帧 */
bool  HWT101_HasYaw(void);                      /* 是否已收到过角度帧 */
uint16_t HWT101_GetGoodCount(void);             /* 合法帧计数(诊断用) */
uint16_t HWT101_GetBadCount(void);              /* 校验错/突变丢弃计数(诊断用) */

#ifdef __cplusplus
}
#endif

#endif /* __HWT101_H */
