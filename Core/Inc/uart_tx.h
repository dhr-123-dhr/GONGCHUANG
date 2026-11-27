/**
  ******************************************************************************
  * @file    uart_tx.h
  * @brief   串口非阻塞 DMA 发送(每路串口一个环形队列)
  * ----------------------------------------------------------------------------
  * 设计:
  *   1) 调用方只管把整条报文交给 UartTx_Send(), 函数立刻返回, 不阻塞;
  *   2) 报文整条 memcpy 进环形 FIFO, 所以调用方的临时缓冲可以马上复用;
  *   3) 后台用 HAL_UART_Transmit_DMA() 从 FIFO 取"当前连续段"发送,
  *      TxCplt 回调里推进 tail 并把下一段接着发出去;
  *   4) 队列满时整条丢弃(绝不拆分报文), 并计入 dropped;
  *   5) 入队可能来自任务也可能来自中断, 用极短的 PRIMASK 临界区保护;
  *   6) 发送卡死保护: UartTx_Tick() 在任务里周期调用, 超时则中止重发.
  *
  * 当前实例(与硬件绑定, 见 uart_tx.c):
  *   UART4  (淘晶驰串口屏) : 512 字节 FIFO
  *   USART3 (HWT101CT 陀螺):  32 字节 FIFO(只有 5 字节指令)
  ******************************************************************************
  */
#ifndef __UART_TX_H
#define __UART_TX_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdint.h>

typedef struct
{
    uint32_t queued;      /* 成功入队的报文数 */
    uint32_t dropped;     /* 队列满/参数非法而丢弃的报文数 */
    uint32_t errors;      /* DMA 启动失败或超时中止次数 */
} UartTxStats;

/* 初始化某路串口的发送 DMA(必须在外设 MX_xxx_Init 之后调用; 幂等) */
void    UartTx_Init(UART_HandleTypeDef *huart);

/* 整条入队, 返回 1 = 已入队, 0 = 队列空间不足/参数非法(整条丢弃) */
uint8_t UartTx_Send(UART_HandleTypeDef *huart, const uint8_t *data, uint16_t len);

/* 发送卡死保护, 在任务里周期调用(1ms/1s 均可, 内部只在超时后才动作) */
void    UartTx_Tick(void);

/* 读取统计(可选, 仅调试用) */
void    UartTx_GetStats(UART_HandleTypeDef *huart, UartTxStats *out);

#ifdef __cplusplus
}
#endif

#endif /* __UART_TX_H */
