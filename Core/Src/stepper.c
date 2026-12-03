/**
  ******************************************************************************
  * @file    stepper.c
  * @brief   4 路 42 步进电机驱动实现(PWM 脉冲 + DIR + 脉冲计数)
  *          GONGCHUANG / STM32F405RGT6
  * ----------------------------------------------------------------------------
  * 数据流: chassis 轮速(mm/s) -> Stepper_SetWheelSpeedAll -> SetSpeed(步/s)
  *         -> DIR + ARR(频率) + CCR(50%)
  * 脉冲计数: 每个定时器更新事件 = 一个完整脉冲, ISR 按 s_dir 累加。
  *           软停(CCR=0)期间不计数(靠 s_active_ccr 判定)。
  * 中断向量(四路都写在本文件, 启动文件里是 [WEAK]):
  *   M1 TIM2  -> TIM2_IRQHandler
  *   M2 TIM3  -> TIM3_IRQHandler
  *   M3 TIM12 -> TIM8_BRK_TIM12_IRQHandler   <<< 不是 TIM12_IRQn
  *   M4 TIM9  -> TIM1_BRK_TIM9_IRQHandler    <<< 不是 TIM9_IRQn
  ******************************************************************************
  */
#include "stepper.h"
#include "gpio.h" 

/* ---- 每个电机的硬件绑定(与本板 .ioc 一致) ---- */
typedef struct {
    TIM_HandleTypeDef *htim;
    uint32_t           channel;
    GPIO_TypeDef      *dir_port;
    uint16_t           dir_pin;
    GPIO_TypeDef      *pul_port;    /* 只用于诊断回读 MODER/AFR */
    uint8_t            pul_idx;
    uint8_t            dir_inv;     /* 1 = DIR 电平取反(该轮实际转向相反时置 1) */
} Stepper_Bind;

static const Stepper_Bind s_bind[STEPPER_NUM] = {
    /* M1 左前: PA5 / TIM2_CH1 / DIR PB1  */
    { &htim2,  TIM_CHANNEL_1, GPIOB, GPIO_PIN_1, GPIOA,  5, 0 },
    /* M2 右前: PA6 / TIM3_CH1 / DIR PC4  */
    { &htim3,  TIM_CHANNEL_1, GPIOC, GPIO_PIN_4, GPIOA,  6, 1 },
    /* M3 左后: PB14 / TIM12_CH1 / DIR PC5 */
    { &htim12, TIM_CHANNEL_1, GPIOC, GPIO_PIN_5, GPIOB, 14, 0 },
    /* M4 右后: PA2 / TIM9_CH1 / DIR PC0  */
    { &htim9,  TIM_CHANNEL_1, GPIOC, GPIO_PIN_0, GPIOA,  2, 1 },
};

/* ---- 运行状态 ---- */
static volatile int32_t  s_steps[STEPPER_NUM];
static volatile int8_t   s_dir[STEPPER_NUM];
static volatile uint16_t s_active_ccr[STEPPER_NUM];
static uint8_t           s_running[STEPPER_NUM];
static float             s_last_step_s[STEPPER_NUM];
static uint32_t          s_softstop[STEPPER_NUM];

Stepper_Dbg g_stepper_dbg;

static float stepper_fabs(float v) { return (v < 0.0f) ? -v : v; }

/* CCER 里对应通道的输出使能位: CH1 -> 0x0001 */
static uint32_t stepper_ccxe_mask(uint32_t ch)
{
    return (uint32_t)TIM_CCER_CC1E << (ch & 0x1FU);
}

/* RCC 里对应定时器的时钟门控位(0 = 时钟没开, 写寄存器会被静默丢弃) */
static uint8_t stepper_clk_enabled(uint8_t id)
{
    switch (id)
    {
    case STEPPER_M1: return ((RCC->APB1ENR & RCC_APB1ENR_TIM2EN)  != 0u) ? 1u : 0u;
    case STEPPER_M2: return ((RCC->APB1ENR & RCC_APB1ENR_TIM3EN)  != 0u) ? 1u : 0u;
    case STEPPER_M3: return ((RCC->APB1ENR & RCC_APB1ENR_TIM12EN) != 0u) ? 1u : 0u;
    default:         return ((RCC->APB2ENR & RCC_APB2ENR_TIM9EN)  != 0u) ? 1u : 0u;
    }
}

void Stepper_RefreshDbg(void)
{
    uint8_t i;

    for (i = 0; i < STEPPER_NUM; ++i)
    {
        TIM_TypeDef *t   = s_bind[i].htim->Instance;
        uint32_t     idx = (uint32_t)s_bind[i].pul_idx;

        g_stepper_dbg.cmd[i]      = s_last_step_s[i];
        g_stepper_dbg.steps[i]    = s_steps[i];
        g_stepper_dbg.psc[i]      = (uint16_t)t->PSC;
        g_stepper_dbg.arr[i]      = (uint16_t)t->ARR;
        g_stepper_dbg.ccr[i]      = (uint16_t)__HAL_TIM_GET_COMPARE(s_bind[i].htim, s_bind[i].channel);
        g_stepper_dbg.cnt[i]      = (uint16_t)t->CNT;
        g_stepper_dbg.cen[i]      = (uint8_t)(((t->CR1  & TIM_CR1_CEN) != 0u) ? 1u : 0u);
        g_stepper_dbg.ccxe[i]     = (uint8_t)(((t->CCER & stepper_ccxe_mask(s_bind[i].channel)) != 0u) ? 1u : 0u);
        g_stepper_dbg.clk_en[i]   = stepper_clk_enabled(i);
        g_stepper_dbg.pin_mode[i] = (uint8_t)((s_bind[i].pul_port->MODER >> (idx * 2u)) & 0x3u);
        g_stepper_dbg.pin_af[i]   = (uint8_t)((s_bind[i].pul_port->AFR[idx >> 3u] >>
                                              ((idx & 7u) * 4u)) & 0xFu);
        g_stepper_dbg.inst[i]     = (uint32_t)(uintptr_t)t;
        g_stepper_dbg.softstop[i] = s_softstop[i];
        g_stepper_dbg.dir[i]      = s_dir[i];
    }
}

/* ---- 一个完整脉冲结束: 计数 ---- */
static void stepper_pulse_isr(uint8_t id)
{
    const Stepper_Bind *b = &s_bind[id];
    uint32_t ccr = __HAL_TIM_GET_COMPARE(b->htim, b->channel);

    if (s_active_ccr[id] != 0u)
    {
        s_steps[id] += s_dir[id];
    }
    s_active_ccr[id] = (uint16_t)ccr;
}

/* ---- 四路中断入口 ---- */
void TIM2_IRQHandler(void)
{
    if ((__HAL_TIM_GET_FLAG(&htim2, TIM_FLAG_UPDATE) != RESET) &&
        (__HAL_TIM_GET_IT_SOURCE(&htim2, TIM_IT_UPDATE) != RESET))
    {
        __HAL_TIM_CLEAR_IT(&htim2, TIM_IT_UPDATE);
        stepper_pulse_isr(STEPPER_M1);
    }
}

void TIM3_IRQHandler(void)
{
    if ((__HAL_TIM_GET_FLAG(&htim3, TIM_FLAG_UPDATE) != RESET) &&
        (__HAL_TIM_GET_IT_SOURCE(&htim3, TIM_IT_UPDATE) != RESET))
    {
        __HAL_TIM_CLEAR_IT(&htim3, TIM_IT_UPDATE);
        stepper_pulse_isr(STEPPER_M2);
    }
}

/* TIM12 与 TIM8 的 break 共享 43 号向量; TIM8 不用, 所以这里只服务 TIM12 */
void TIM8_BRK_TIM12_IRQHandler(void)
{
    if ((__HAL_TIM_GET_FLAG(&htim12, TIM_FLAG_UPDATE) != RESET) &&
        (__HAL_TIM_GET_IT_SOURCE(&htim12, TIM_IT_UPDATE) != RESET))
    {
        __HAL_TIM_CLEAR_IT(&htim12, TIM_IT_UPDATE);
        stepper_pulse_isr(STEPPER_M3);
    }
}

/* TIM9 与 TIM1 的 break 共享 24 号向量; TIM1 不用, 所以这里只服务 TIM9 */
void TIM1_BRK_TIM9_IRQHandler(void)
{
    if ((__HAL_TIM_GET_FLAG(&htim9, TIM_FLAG_UPDATE) != RESET) &&
        (__HAL_TIM_GET_IT_SOURCE(&htim9, TIM_IT_UPDATE) != RESET))
    {
        __HAL_TIM_CLEAR_IT(&htim9, TIM_IT_UPDATE);
        stepper_pulse_isr(STEPPER_M4);
    }
}

void Stepper_Init(void)
{
    uint8_t i;

    /* 0) 兜底: 显式打开 4 个定时器时钟(幂等) */
    __HAL_RCC_TIM2_CLK_ENABLE();
    __HAL_RCC_TIM3_CLK_ENABLE();
    __HAL_RCC_TIM9_CLK_ENABLE();
    __HAL_RCC_TIM12_CLK_ENABLE();

    /* 1) 统一到 1MHz 计数基准:
     *    TIM2/TIM3/TIM12 (APB1, 定时器时钟 84MHz)  -> PSC = 83
     *    TIM9            (APB2, 定时器时钟 168MHz) -> PSC = 167 */
    __HAL_TIM_SET_PRESCALER(&htim2,   83u);
    __HAL_TIM_SET_PRESCALER(&htim3,   83u);
    __HAL_TIM_SET_PRESCALER(&htim12,  83u);
    __HAL_TIM_SET_PRESCALER(&htim9,  167u);

    /* PSC 是预装载的, 发一次 UG 立刻锁存(同时把 CNT 清零) */
    htim2.Instance->EGR  = TIM_EGR_UG;
    htim3.Instance->EGR  = TIM_EGR_UG;
    htim12.Instance->EGR = TIM_EGR_UG;
    htim9.Instance->EGR  = TIM_EGR_UG;

    for (i = 0; i < STEPPER_NUM; ++i)
    {
        TIM_HandleTypeDef *h = s_bind[i].htim;

        __HAL_TIM_ENABLE_OCxPRELOAD(h, s_bind[i].channel);
        __HAL_TIM_SET_AUTORELOAD(h, 65535u);
        __HAL_TIM_SET_COMPARE(h, s_bind[i].channel, 0u);

        /* DIR 给确定电平(正方向); dir_inv 的电机取反 */
        HAL_GPIO_WritePin(s_bind[i].dir_port, s_bind[i].dir_pin,
                          s_bind[i].dir_inv ? GPIO_PIN_SET : GPIO_PIN_RESET);

        s_steps[i]       = 0;
        /* 计数沿用运动学正方向. dir_inv 只翻 DIR 引脚, 不翻脉冲符号,
         * 否则右前/右后两轮的步数和逆解反号, 正解会把直行积成斜向. */
        s_dir[i]         = 1;
        s_active_ccr[i]  = 0u;
        s_running[i]     = 0u;
        s_last_step_s[i] = 0.0f;
        s_softstop[i]    = 0u;

        /* 更新中断: 每个完整脉冲计一次数 */
        __HAL_TIM_ENABLE_IT(h, TIM_IT_UPDATE);

        /* 通道一次性常开(直接写寄存器, 不走 HAL_TIM_PWM_Start:
         * HAL 的 Start 在通道状态非 READY 时会静默返回 HAL_ERROR) */
        g_stepper_dbg.ch_state[i] = (uint8_t)TIM_CHANNEL_STATE_GET(h, s_bind[i].channel);
        TIM_CCxChannelCmd(h->Instance, s_bind[i].channel, TIM_CCx_ENABLE);
        __HAL_TIM_ENABLE(h);
    }

    Stepper_RefreshDbg();

    /* 2) 脉冲计数中断优先级 5(与 DMA 一致, 兼容 FreeRTOS 临界区)
     *    M1 TIM2 -> TIM2_IRQn(28)
     *    M2 TIM3 -> TIM3_IRQn(29)
     *    M3 TIM12-> TIM8_BRK_TIM12_IRQn(43)  与 TIM8 break 共享, TIM8 不用
     *    M4 TIM9 -> TIM1_BRK_TIM9_IRQn(24)   与 TIM1 break 共享, TIM1 不用 */
    HAL_NVIC_SetPriority(TIM2_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(TIM2_IRQn);
    HAL_NVIC_SetPriority(TIM3_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(TIM3_IRQn);
    HAL_NVIC_SetPriority(TIM8_BRK_TIM12_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(TIM8_BRK_TIM12_IRQn);
    HAL_NVIC_SetPriority(TIM1_BRK_TIM9_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(TIM1_BRK_TIM9_IRQn);
}

void Stepper_SetSpeed(uint8_t id, float step_s)
{
    const Stepper_Bind *b;
    float    last, delta, req, v;
    uint32_t arr, ccr;
    uint8_t  hold_dir = 0u;

    if (id >= STEPPER_NUM) return;
    b = &s_bind[id];

    /* 步频变化率限幅(平滑 PWM 跳变, 抑制起步丢步) */
    last  = s_last_step_s[id];
    req   = step_s;
    delta = step_s - last;
    if (delta >  STEPPER_MAX_DELTA_STEP_S) step_s = last + STEPPER_MAX_DELTA_STEP_S;
    if (delta < -STEPPER_MAX_DELTA_STEP_S) step_s = last - STEPPER_MAX_DELTA_STEP_S;

    /* 目标与当前异号, 且当前步频仍会出脉冲: 本拍只往 0 收, 不写新 DIR.
     * 速度过零(下一拍 |s_last| 已低于出脉冲门槛)才允许换向. */
    if (((req * last) < 0.0f) && (stepper_fabs(last) >= STEPPER_MIN_STEP_S))
    {
        hold_dir = 1u;
        if (last > 0.0f)
        {
            step_s = last - STEPPER_MAX_DELTA_STEP_S;
            if (step_s < 0.0f) step_s = 0.0f;
        }
        else
        {
            step_s = last + STEPPER_MAX_DELTA_STEP_S;
            if (step_s > 0.0f) step_s = 0.0f;
        }
    }

    v = stepper_fabs(step_s);
    if (v > STEPPER_MAX_STEP_S) v = STEPPER_MAX_STEP_S;

    s_last_step_s[id] = (step_s < 0.0f) ? -v : v;

    /* 低速: 软停止(只写 CCR=0, 预装载 -> 当前脉冲完整输出后才生效) */
    if (v < STEPPER_MIN_STEP_S)
    {
        if (s_softstop[id] < 0xFFFFFFFFu) s_softstop[id]++;
        __HAL_TIM_SET_COMPARE(b->htim, b->channel, 0u);
        s_running[id] = 0u;
        return;
    }

    /* 方向(过零前的那几拍不写, 避免脉冲还在走就翻 DIR) */
    if (hold_dir == 0u)
    {
        GPIO_PinState lvl = (step_s >= 0.0f) ? GPIO_PIN_RESET : GPIO_PIN_SET;

        if (b->dir_inv)
        {
            lvl = (lvl == GPIO_PIN_SET) ? GPIO_PIN_RESET : GPIO_PIN_SET;
        }
        HAL_GPIO_WritePin(b->dir_port, b->dir_pin, lvl);

        s_dir[id] = (int8_t)((step_s >= 0.0f) ? 1 : -1);
    }

    /* 频率: ARR = 1MHz / 步频 - 1, 占空比 50%(用四舍五入避免系统性偏快) */
    arr = (uint32_t)((float)STEPPER_TIMER_FREQ_HZ / v + 0.5f);
    if (arr < 2u)     arr = 2u;
    if (arr > 65535u) arr = 65535u;
    ccr = arr / 2u;

    __HAL_TIM_SET_AUTORELOAD(b->htim, arr - 1u);
    __HAL_TIM_SET_COMPARE(b->htim, b->channel, ccr);

    if (!s_running[id])
    {
        /* 从停止状态启动: 必须 UG 锁存新 ARR, 否则第一个周期沿用旧值 */
        if (s_active_ccr[id] == 0u)
        {
            b->htim->Instance->EGR = TIM_EGR_UG;
            __HAL_TIM_CLEAR_FLAG(b->htim, TIM_FLAG_UPDATE);
            s_active_ccr[id] = (uint16_t)ccr;
            s_running[id]    = 1u;
        }
    }
}

void Stepper_SetWheelSpeed(uint8_t id, float mm_s)
{
    Stepper_SetSpeed(id, mm_s * MECANUM_STEPS_PER_MM);
}

void Stepper_SetWheelSpeedAll(const float mm_s[STEPPER_NUM])
{
    uint8_t i;

    for (i = 0; i < STEPPER_NUM; ++i)
    {
        Stepper_SetWheelSpeed(i, mm_s[i]);
    }
    Stepper_RefreshDbg();
}

void Stepper_Brake(uint8_t id)
{
    if (id >= STEPPER_NUM) return;

    s_last_step_s[id] = 0.0f;
    s_running[id]     = 0u;
    __HAL_TIM_SET_COMPARE(s_bind[id].htim, s_bind[id].channel, 0u);
}

void Stepper_StopAll(void)
{
    uint8_t i;

    for (i = 0; i < STEPPER_NUM; ++i)
    {
        s_last_step_s[i] = 0.0f;
        s_running[i]     = 0u;
        __HAL_TIM_SET_COMPARE(s_bind[i].htim, s_bind[i].channel, 0u);
    }
}

int32_t Stepper_GetSteps(uint8_t id)
{
    if (id >= STEPPER_NUM) return 0;
    return s_steps[id];
}

void Stepper_GetStepsAll(int32_t steps[STEPPER_NUM])
{
    uint8_t i;

    if (steps == 0) return;
    for (i = 0; i < STEPPER_NUM; ++i) steps[i] = s_steps[i];
}
