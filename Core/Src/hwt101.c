/**
  ******************************************************************************
  * @file    hwt101.c
  * @brief   HWT101CT 航向角传感器驱动实现(USART3 中断接收 + 11 字节状态机)
  * @note    本文件为手写代码, 不依赖 CubeMX 重新生成(只 include 它的 usart.h)
  ******************************************************************************
  */
#include "hwt101.h"
#include "usart.h"       /* huart3(IMU) / huart4(串口屏) */
#include "path_plan.h"    /* PathPlan_OnRxByte: 同一个 UART 回调里按外设分发 */
#include "uart_tx.h"      /* 指令发送走 USART3 的 DMA 环形队列, 不阻塞 */
#include <math.h>

/* ---- 接收 ---- */
static UART_HandleTypeDef *s_uart;      /* IMU 所在串口句柄 */
static uint8_t  s_rx3;                  /* USART3 单字节接收缓冲 */
static uint8_t  s_rx4;                  /* UART4(串口屏) 单字节接收缓冲 */

/* ---- 解析状态机 ---- */
static uint8_t  s_st;                   /* 0=等帧头 1=等TYPE 2=收8字节数据 3=等SUM */
static uint8_t  s_type;
static uint8_t  s_buf[8];               /* DATA1..DATA4 共 8 字节 */
static uint8_t  s_idx;
static uint8_t  s_sum;
static uint32_t s_t_byte;               /* 最后一个字节到达时刻(半帧超时) */
static uint32_t s_t_frame;              /* 最后一个合法帧时刻(离线判定) */

/* ---- 输出 ---- */
static float    s_yaw;                  /* 度, +-180, 逆时针为正 */
static float    s_yaw_rate;             /* 度/s (仅调试用) */
static bool     s_online;
static bool     s_have_yaw;
static uint16_t s_good;                 /* 合法帧计数 */
static uint16_t s_bad;                  /* 校验错 + 突变丢弃计数 */

/* 小端拼 int16: 手册强调高字节必须先转【有符号】再左移, 否则负数会错 */
static int16_t hwt_le16(const uint8_t *p)
{
    return (int16_t)(((int16_t)p[1] << 8) | (uint16_t)p[0]);
}

/* 一帧校验通过后的处理 */
static void hwt_frame_done(void)
{
    if (s_type == HWT101_TYPE_ANGLE)
    {
        float y = ((float)hwt_le16(&s_buf[4]) / 32768.0f) * 180.0f;   /* DATA3 = Yaw */
        float d = y - s_yaw;

        /* 跨 ±180 时 yaw 会回绕(例如 -179.9 -> +179.5), 差值必须先归一到
         * (-180,180], 否则会被当成 ~360 度的坏帧, 连续被丢后判离线
         * (屏上就从角度变成 "---"). 归一后仍超过 HWT101_JUMP_DEG 才是真突变
         * (200Hz 下正常一帧最多转 0.5 度). */
        while (d >   180.0f) d -= 360.0f;
        while (d <= -180.0f) d += 360.0f;

        if (s_have_yaw && (fabsf(d) > HWT101_JUMP_DEG))
        {
            s_bad++;
            return;
        }

        s_yaw      = y;
        s_have_yaw = true;
        s_good++;
        s_t_frame  = HAL_GetTick();
        s_online   = true;
    }
    else if (s_type == HWT101_TYPE_GYRO)
    {
        /* DATA3 = 校准后的 Wz */
        s_yaw_rate = ((float)hwt_le16(&s_buf[4]) / 32768.0f) * 2000.0f;
    }
    else
    {
        /* 其它 TYPE: 忽略 */
    }
}

/**
  * @brief 逐字节喂入解析状态机(在 USART3 接收中断里调用)
  * @note  校验错时把当前字节当作可能的帧头重新同步, 不盲跳整帧
  */
void HWT101_OnRxByte(uint8_t b)
{
    s_t_byte = HAL_GetTick();

    switch (s_st)
    {
    case 0u:                                  /* 等帧头 */
        if (b == HWT101_HDR)
        {
            s_sum = b;
            s_st  = 1u;
        }
        break;

    case 1u:                                  /* 等 TYPE */
        if ((b == HWT101_TYPE_ANGLE) || (b == HWT101_TYPE_GYRO))
        {
            s_type = b;
            s_sum += b;
            s_idx  = 0u;
            s_st   = 2u;
        }
        else if (b == HWT101_HDR)
        {
            s_sum = b;                        /* 连续帧头: 留在本状态重新同步 */
        }
        else
        {
            s_bad++;
            s_st = 0u;
        }
        break;

    case 2u:                                  /* 收 8 字节数据 */
        s_buf[s_idx] = b;
        s_idx++;
        s_sum += b;
        if (s_idx >= 8u) s_st = 3u;
        break;

    case 3u:                                  /* 等校验字节 */
        if (b == s_sum) hwt_frame_done();
        else            s_bad++;
        s_st = 0u;
        break;

    default:
        s_st = 0u;
        break;
    }
}

/**
  * @brief 1ms 调用: 半帧超时复位状态机 + 离线判定
  */
void HWT101_Tick(void)
{
    uint32_t now = HAL_GetTick();

    /* 半帧卡住(干扰/掉字节): 复位状态机, 否则会一直等下去 */
    if ((s_st != 0u) && ((now - s_t_byte) > HWT101_FRAME_TIMEOUT_MS))
    {
        s_st = 0u;
    }

    /* 连续 200ms 没有合法帧 -> 判离线(底层可据此退化) */
    if (s_have_yaw && ((now - s_t_frame) > HWT101_OFFLINE_MS))
    {
        s_online = false;
    }
}

/**
  * @brief 底层发一条 5 字节写指令: FF AA reg L H
  * @note  走 USART3 的 DMA 环形队列(整条入队后立即返回), 只在初始化/零偏
  *        切换时调用; 随后的 HAL_Delay(2) 保证指令之间的最小间隔
  *        (5 字节 @115200 约 0.43ms, 队列最坏两条也不到 1ms).
  */
void HWT101_SendCmd(uint8_t reg, uint16_t val)
{
    uint8_t f[5];

    if (s_uart == NULL) return;

    f[0] = 0xFFu;
    f[1] = 0xAAu;
    f[2] = reg;
    f[3] = (uint8_t)(val & 0x00FFu);
    f[4] = (uint8_t)((val >> 8) & 0x00FFu);

    (void)UartTx_Send(s_uart, f, 5u);
    HAL_Delay(2);                            /* 指令之间留最小间隔 */
}

/**
  * @brief 车已完全静止: 进入手动获取零偏(FF AA A6 01 00)
  */
void HWT101_BiasStart(void)
{
    HWT101_SendCmd(HWT101_REG_MANUALCALI, HWT101_CALI_ENTER);
}

/**
  * @brief 电机要转动之前: 退出手动获取零偏(FF AA A6 04 00)
  */
void HWT101_BiasEnd(void)
{
    HWT101_SendCmd(HWT101_REG_MANUALCALI, HWT101_CALI_EXIT);
}

float HWT101_GetYaw(void)              { return s_yaw; }
float HWT101_GetYawRate(void)          { return s_yaw_rate; }
bool  HWT101_IsOnline(void)            { return s_online; }
bool  HWT101_HasYaw(void)              { return s_have_yaw; }
uint16_t HWT101_GetGoodCount(void)     { return s_good; }
uint16_t HWT101_GetBadCount(void)      { return s_bad; }

/**
  * @brief 初始化: 开中断接收 -> 等首帧(<=200ms) -> 解锁 -> 归零 -> 500ms
  * @note  内部有约 1s 的 HAL_Delay, 应在调度器启动前或专用任务里调用
  */
void HWT101_Init(UART_HandleTypeDef *huart)
{
    uint32_t t0;

    s_uart     = huart;
    UartTx_Init(huart);                      /* 指令发送走 DMA(先于任何 SendCmd) */
    s_st       = 0u;
    s_type     = 0u;
    s_idx      = 0u;
    s_sum      = 0u;
    s_yaw      = 0.0f;
    s_yaw_rate = 0.0f;
    s_online   = false;
    s_have_yaw = false;
    s_good     = 0u;
    s_bad      = 0u;
    s_t_byte   = HAL_GetTick();
    s_t_frame  = HAL_GetTick();

    (void)HAL_UART_Receive_IT(huart, &s_rx3, 1u);

    /* 1) 等第一帧: 能收到 = 波特率/输出频率配对了 */
    t0 = HAL_GetTick();
    while ((!s_have_yaw) && ((HAL_GetTick() - t0) < 200u))
    {
        HAL_Delay(1);
    }

    /* 2) 归零: HWT101 有掉电保护, 上电 yaw 是上次断电时的值, 必须清零。
     *    按手册: 解锁 -> 200ms -> CALIYAW=0 -> 500ms (不保存: 每次上电都归零, 省 flash 写入) */
    if (s_have_yaw)
    {
        HWT101_SendCmd(HWT101_REG_KEY,     HWT101_KEY_UNLOCK);
        HAL_Delay(200);
        HWT101_SendCmd(HWT101_REG_CALIYAW, 0x0000u);
        HAL_Delay(500);

        /* 归零后重建基准: 下一帧直接采用, 不做突变判定 */
        s_yaw      = 0.0f;
        s_have_yaw = false;
        s_t_frame  = HAL_GetTick();
    }
}

/* ============ UART 回调(全工程唯一, 按外设分发) ============ */

/**
  * @brief 接收完成回调: USART3 = IMU, UART4 = 串口屏
  * @note  必须在这里立刻重新挂接下一字节, 否则只收一个字节就停了
  */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART3)
    {
        HWT101_OnRxByte(s_rx3);
        (void)HAL_UART_Receive_IT(huart, &s_rx3, 1u);
    }
    else if (huart->Instance == UART4)
    {
        PathPlan_OnRxByte(s_rx4);            /* 串口屏: 逐字节喂 A* 收包状态机 */
        (void)HAL_UART_Receive_IT(huart, &s_rx4, 1u);
    }
    else
    {
        /* 其它串口与本工程无关 */
    }
}

/**
  * @brief 串口错误回调(溢出 ORE / 帧错 / 噪声)
  * @note  出错后 HAL 会把中断接收停掉, 必须重新挂上, 否则永久收不到数据
  */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART3)
    {
        (void)HAL_UART_Receive_IT(huart, &s_rx3, 1u);
    }
    else if (huart->Instance == UART4)
    {
        (void)HAL_UART_Receive_IT(huart, &s_rx4, 1u);
    }
    else
    {
        /* 其它串口与本工程无关 */
    }
}

/**
  * @brief 启动串口屏(UART4)的单字节中断接收
  * @note  串口屏与  IMU 共用本文件的 HAL_UART_RxCpltCallback, 所以
  *        接收缓冲与重新挂接都放在这里, 避免两个文件各用一个缓冲导致首字节错位
  */
void HWT101_StartScreenRx(void)
{
    (void)HAL_UART_Receive_IT(&huart4, &s_rx4, 1u);
}
