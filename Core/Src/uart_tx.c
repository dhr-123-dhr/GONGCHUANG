/**
  ******************************************************************************
  * @file    uart_tx.c
  * @brief   串口非阻塞 DMA 发送实现(环形 FIFO + 分块 DMA)
  * ----------------------------------------------------------------------------
  * DMA 资源(STM32F405, 与现有 I2C1/USART1 的 DMA 不冲突):
  *   UART4_TX  -> DMA1 Stream4, Channel4   (串口屏)
  *   USART3_TX -> DMA1 Stream3, Channel4   (HWT101 指令)
  * 中断处理函数放在本文件(启动文件里是 WEAK), 与 stepper.c 自建 TIM 中断
  * 的做法一致, 不改 stm32f4xx_it.c / usart.c / dma.c 的生成代码.
  *
  * 发送流程:
  *   UartTx_Send() 整条入队 -> 若空闲, 启动当前连续段 DMA
  *   TxCplt 回调   推进 tail -> 若还有数据, 启动下一段(处理环形回绕)
  *
  * 线程/中断安全:
  *   head 可能被任务或 UART RX 中断改写, tail/busy 在 DMA 完成中断里改写,
  *   全部用 PRIMASK 临界区保护(临界区内只做 memcpy 和启动 DMA, 微秒级).
  ******************************************************************************
  */
#include "uart_tx.h"
#include "usart.h"
#include <string.h>

#define UART_TX_CH_NUM        2u
#define UART4_TX_BUF_SIZE     512u    /* 串口屏: t1 报文最长约 200 字节 */
#define USART3_TX_BUF_SIZE     32u    /* 陀螺指令: 每条 5 字节 */
#define UART_TX_IRQ_PRIO       5u     /* 与现有 DMA/串口一致 = configMAX_SYSCALL */
#define UART_TX_BAUD        115200u

/* DMA 句柄(供本文件的 IRQ 处理函数使用) */
DMA_HandleTypeDef hdma_uart4_tx;
DMA_HandleTypeDef hdma_usart3_tx;

typedef struct
{
    UART_HandleTypeDef *huart;
    uint8_t            *buf;
    uint16_t            size;      /* 必须是 2 的幂 */
    volatile uint16_t   head;      /* 生产者: 下一个写入位置 */
    volatile uint16_t   tail;      /* 消费者: 当前 DMA 段的起点 */
    volatile uint16_t   inflight;  /* 本段 DMA 的字节数 */
    volatile uint8_t    busy;      /* 1 = 有 DMA 正在发送 */
    volatile uint32_t   t_start;   /* 本段启动时刻(HAL_GetTick), 用于超时保护 */
    UartTxStats         stats;
} UartTxCh;

static uint8_t s_buf4[UART4_TX_BUF_SIZE];
static uint8_t s_buf3[USART3_TX_BUF_SIZE];

static UartTxCh s_ch[UART_TX_CH_NUM] =
{
    { &huart4, s_buf4, UART4_TX_BUF_SIZE,  0u, 0u, 0u, 0u, 0u, { 0u, 0u, 0u } },
    { &huart3, s_buf3, USART3_TX_BUF_SIZE, 0u, 0u, 0u, 0u, 0u, { 0u, 0u, 0u } }
};

/* ================= 临界区(任务/中断通用) ================= */
static uint32_t tx_lock(void)
{
    uint32_t pm = __get_PRIMASK();
    __disable_irq();
    return pm;
}

static void tx_unlock(uint32_t pm)
{
    __set_PRIMASK(pm);
}

static UartTxCh *tx_find(UART_HandleTypeDef *huart)
{
    uint8_t i;

    for (i = 0u; i < UART_TX_CH_NUM; ++i)
    {
        if (s_ch[i].huart == huart) return &s_ch[i];
    }
    return 0;
}

/* ================= 启动当前连续段(必须在临界区内调用) ================= */
static void tx_kick(UartTxCh *c)
{
    uint16_t head = c->head;
    uint16_t tail = c->tail;
    uint16_t n;

    if (c->busy || (head == tail)) return;

    if (head > tail) n = (uint16_t)(head - tail);          /* 未回绕 */
    else             n = (uint16_t)(c->size - tail);       /* 先发到缓冲末尾 */

    c->inflight = n;
    c->busy     = 1u;
    c->t_start  = HAL_GetTick();

    if (HAL_UART_Transmit_DMA(c->huart, &c->buf[tail], n) != HAL_OK)
    {
        /* 启动失败(通常是 gState 还停在 BUSY_TX):
         * 这里不调用 HAL_UART_AbortTransmit —— 它内部会轮询 HAL_GetTick,
         * 而当前处于 PRIMASK 临界区, 时基中断进不来, 可能死等.
         * 改为保持 busy 并把 inflight 清零, 由任务里的 UartTx_Tick()
         * 在 10ms 后于任务上下文安全地中止并从 tail 重发本段. */
        c->busy     = 1u;
        c->inflight = 0u;
        c->t_start  = HAL_GetTick();
        c->stats.errors++;
    }
}

/* ================= DMA 初始化 ================= */
static void tx_dma_setup(UART_HandleTypeDef *huart, DMA_HandleTypeDef *hdma,
                         DMA_Stream_TypeDef *stream, IRQn_Type irqn)
{
    memset(hdma, 0, sizeof(*hdma));

    hdma->Instance                 = stream;
    hdma->Init.Channel             = DMA_CHANNEL_4;
    hdma->Init.Direction           = DMA_MEMORY_TO_PERIPH;
    hdma->Init.PeriphInc           = DMA_PINC_DISABLE;
    hdma->Init.MemInc              = DMA_MINC_ENABLE;
    hdma->Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    hdma->Init.MemDataAlignment    = DMA_MDATAALIGN_BYTE;
    hdma->Init.Mode                = DMA_NORMAL;
    hdma->Init.Priority            = DMA_PRIORITY_LOW;
    hdma->Init.FIFOMode            = DMA_FIFOMODE_DISABLE;

    (void)HAL_DMA_Init(hdma);
    __HAL_LINKDMA(huart, hdmatx, *hdma);

    HAL_NVIC_SetPriority(irqn, UART_TX_IRQ_PRIO, 0);
    HAL_NVIC_EnableIRQ(irqn);
}

void UartTx_Init(UART_HandleTypeDef *huart)
{
    if (huart == 0) return;
    if (huart->hdmatx != 0) return;            /* 已初始化过, 幂等 */

    __HAL_RCC_DMA1_CLK_ENABLE();

    if (huart->Instance == UART4)
    {
        tx_dma_setup(huart, &hdma_uart4_tx, DMA1_Stream4, DMA1_Stream4_IRQn);
    }
    else if (huart->Instance == USART3)
    {
        tx_dma_setup(huart, &hdma_usart3_tx, DMA1_Stream3, DMA1_Stream3_IRQn);
    }
    else
    {
        /* 其它串口不参与本模块 */
    }
}

/* ================= 入队 ================= */
uint8_t UartTx_Send(UART_HandleTypeDef *huart, const uint8_t *data, uint16_t len)
{
    UartTxCh *c = tx_find(huart);
    uint32_t  pm;
    uint16_t  head, tail, used, space, i;
    uint8_t   ok = 0u;

    if ((c == 0) || (c->huart->hdmatx == 0) || (data == 0) ||
        (len == 0u) || (len >= c->size))
    {
        if (c != 0) c->stats.dropped++;
        return 0u;
    }

    pm   = tx_lock();
    head = c->head;
    tail = c->tail;

    used  = (uint16_t)((head + c->size - tail) & (uint16_t)(c->size - 1u));
    space = (uint16_t)(c->size - 1u - used);           /* 留 1 字节区分空/满 */

    if (len <= space)
    {
        for (i = 0u; i < len; ++i)
        {
            c->buf[head] = data[i];
            head++;
            if (head >= c->size) head = 0u;
        }
        c->head = head;
        c->stats.queued++;
        ok = 1u;
    }
    else
    {
        c->stats.dropped++;                            /* 整条丢弃, 不拆包 */
    }

    if (ok != 0u) tx_kick(c);
    tx_unlock(pm);

    return ok;
}

/* ================= 发送完成回调(全局唯一) ================= */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    UartTxCh *c = tx_find(huart);
    uint32_t  pm;
    uint16_t  t;

    if (c == 0) return;

    pm = tx_lock();

    t = (uint16_t)(c->tail + c->inflight);
    if (t >= c->size) t = (uint16_t)(t - c->size);

    c->tail     = t;
    c->inflight = 0u;
    c->busy     = 0u;
    tx_kick(c);                                        /* 还有数据就续发下一段 */

    tx_unlock(pm);
}

/* ================= DMA 中断入口(启动文件里为 WEAK) ================= */
void DMA1_Stream3_IRQHandler(void)
{
    HAL_DMA_IRQHandler(&hdma_usart3_tx);
}

void DMA1_Stream4_IRQHandler(void)
{
    HAL_DMA_IRQHandler(&hdma_uart4_tx);
}

/* ================= 卡死保护(任务上下文) ================= */
void UartTx_Tick(void)
{
    uint8_t  i;
    uint32_t pm;

    for (i = 0u; i < UART_TX_CH_NUM; ++i)
    {
        UartTxCh *c = &s_ch[i];
        uint32_t  limit;

        if (!c->busy) continue;

        /* 本段理论发送时间(ms) x 3 + 10ms 余量 */
        limit = (uint32_t)c->inflight * 10u * 1000u / UART_TX_BAUD;
        limit = limit * 3u + 10u;

        if ((HAL_GetTick() - c->t_start) <= limit) continue;

        (void)HAL_UART_AbortTransmit(c->huart);        /* 任务上下文, 可安全等待 */

        pm = tx_lock();
        if (c->busy)                                   /* 回调没来得及处理才重置 */
        {
            c->busy     = 0u;
            c->inflight = 0u;
            c->stats.errors++;
            tx_kick(c);
        }
        tx_unlock(pm);
    }
}

/* ================= 统计 ================= */
void UartTx_GetStats(UART_HandleTypeDef *huart, UartTxStats *out)
{
    UartTxCh *c = tx_find(huart);

    if ((c == 0) || (out == 0)) return;

    out->queued  = c->stats.queued;
    out->dropped = c->stats.dropped;
    out->errors  = c->stats.errors;
}
