/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "chassis.h"
#include "stepper.h"
#include "hwt101.h"
#include "usart.h"      /* huart3 = HWT101(USART3) */
#include "gc_config.h"
#include "path_plan.h"
#include "uart_tx.h"    /* 串口屏/陀螺指令的非阻塞 DMA 发送 */
#include <math.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* ===== 上电调试模式 =====
 * 1 = 开环直走(第一次上电先验这个): 不依赖陀螺仪, 直接给 4 轮同速,
 *     用脉冲计数当虚拟里程, 到距离就停。
 * 2 = 闭环航点: 梯形规划 + 陀螺锁航向 + 麦轮逆解。
 *
 * ★ 分层(对齐 Robot): 命令层(航点编排)放 defaultTask(低优先级),11
 *   1ms 控制环放 chassisTask。以后要加串口打印/纠偏等待, 一律放 defaultTask,
 *   绝不能在 chassisTask 里做任何阻塞操作, 否则 1ms 节拍崩掉。
 */
#define BRINGUP_MODE       2

#define STRAIGHT_MM         500.0f    /* mode 1: 直走距离 mm   */
#define STRAIGHT_SPEED_MM_S 100.0f    /* mode 1: 直走速度 mm/s */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
/* 1ms 底盘任务: PID -> 麦轮逆解 -> 轮速 -> 脉冲 */
osThreadId_t chassisTaskHandle;
const osThreadAttr_t chassisTask_attributes = {
  .name = "chassisTask",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityAboveNormal,
};

/* 陀螺仪任务: HWT101CT(USART3 中断接收) -> 每 1ms 喂 yaw/角速度给底盘
 * 优先级高于 chassisTask, 但每拍 vTaskDelayUntil(1ms) 挂起, 不抢控制环。 */
osThreadId_t gyroTaskHandle;
const osThreadAttr_t gyroTask_attributes = {
  .name = "gyroTask",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityHigh,
};

/* t1 计时状态(无条件编译: gc_theta_tick 与执行器都要用).
 * 放在 BRINGUP_MODE 条件块之外, 保证切换到其它 BRINGUP_MODE 也能编过. */
static uint8_t    s_timing;       /* 1 = 正在计时(从开跑到回出发点) */
static TickType_t s_t_run_start;  /* 计时起点(车刚开始动那一刻) */
static TickType_t s_t_run_end;    /* 计时终点(回到出发点/任务结束那一刻) */
static uint32_t   s_t_theta;      /* t1 计时刷新 10Hz 节拍(HAL_GetTick, ms) */
static uint32_t   s_t_show = 0xFFFFFFFFu; /* 上次显示的分位值; 初值非0, 保证上电先发一次"0.0" */

#if (BRINGUP_MODE == 2)
/* ============ 路径执行器状态(命令层, 最低优先级) ============
 * 流程: 屏发整包 -> path_plan 内部跑 A* + 刷屏 -> 等 GC_RUN_DELAY_MS -> 逐段执行
 *       全部跑完 -> 复位, 等下一次新计划 */
typedef enum {
  EX_IDLE = 0,     /* 等新计划 */
  EX_DELAY,        /* 新计划已生成, 等 2s 再开跑 */
  EX_TURN,         /* 转向前进方向(路网段) */
  EX_MOVE,         /* 平移到本子段终点 */
  EX_CLAW          /* 到站后把爪子转到指定角度 */
} ExState;

static ExState    s_ex;           /* 执行状态 */
static uint16_t   s_seq_seen;     /* 已经执行过的 plan_seq */
static uint16_t   s_step;         /* 当前步下标 */
static uint8_t    s_pt;           /* 当前子段的目标点下标(>=1) */
static TickType_t s_t_wait;       /* 延时到期时刻 */
static float      s_dir;          /* 当前子段方向(度, 场地系) */
#endif
/* USER CODE END Variables */
/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  /* 512*4 = 2048 字节: 命令层里 PathPlan_SendText() 有 224 字节局部缓冲(组 t1 报文),
   *   原来的 128*4 = 512 字节会栈溢出 -> 一给屏回包就整机卡死。 */
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
void StartChassisTask(void *argument);
void StartGyroTask(void *argument);

/* 路径执行器(实现在 USER CODE BEGIN Application 里) */
static int16_t gc_iabs(int16_t v);
static float   gc_seg_dir(int16_t x0, int16_t y0, int16_t x1, int16_t y1);
static float   gc_boot_heading(int16_t sx, int16_t sy);
static uint8_t gc_claw_angle(uint8_t act, float *ang);
static void    gc_run_step(TickType_t now);
static void    gc_theta_tick(void);      /* 10Hz: 把场地系航向刷到屏 t1 */
/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */
  /* 底盘层要清零位姿/复位 PID; 步进层要配置 PSC/ARR/CCR 与中断(定时器已初始化) */
  chassis_init();
  Stepper_Init();
  PathPlan_Init();      /* 清收包状态机 + 启动 UART4 中断接收(串口屏) */
  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* 1ms 控制任务 + 1ms 陀螺仪任务(陀螺初始化在任务里做, 因为要阻塞校准) */
  chassisTaskHandle = osThreadNew(StartChassisTask, NULL, &chassisTask_attributes);
  gyroTaskHandle    = osThreadNew(StartGyroTask, NULL, &gyroTask_attributes);
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* USER CODE BEGIN StartDefaultTask */
  (void)argument;

#if (BRINGUP_MODE == 2)
  /* ================= 命令层(最低优先级): 串口屏 -> A* -> 逐段执行 =================
   * ★ 本任务只做"解析 + 编排", 绝不阻塞; 真正的 1ms 控制在 chassisTask 里。
   * chassis_move_to / chassis_headturn 是"发起-查询"语义: 反复传同一个目标不会
   * 重置, 到位返回 true, 所以每 1ms 推一拍即可。 */
  s_ex       = EX_IDLE;
  s_seq_seen = PathPlan_GetPlanSeq();

  for (;;)
  {
    TickType_t now = xTaskGetTickCount();

    PathPlan_Tick();           /* 500ms 空闲 -> A* 重算 + 刷屏 t1 */

    gc_run_step(now);

    UartTx_Tick();             /* 串口 DMA 发送卡死保护(正常时不做事) */

    gc_theta_tick();           /* 10Hz: 场地系航向刷到 t1(路径保持窗口内不发) */

    osDelay(1);                /* 1ms 轮询; 优先级最低, 不抢控制环 */
  }
#else
  for (;;)
  {
    UartTx_Tick();    /* 保持 DMA 发送队列的卡死保护 */
    gc_theta_tick();  /* 10Hz 航向显示 */
    osDelay(100);     /* mode 1: 命令层不参与, 保留 10Hz 刷新节拍 */
  }
#endif
  /* USER CODE END StartDefaultTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

#if (BRINGUP_MODE == 2)
/* ==================== 路径执行器实现 ==================== */
static TickType_t s_t_seg;
static uint16_t   s_wd_step;      /* 看门狗记录的 (step, pt) */
static uint8_t    s_wd_pt;
static uint8_t    s_pre_on;       /* 1 = 本子段已进入进站预转 */
static float      s_pre_ang;      /* 预转目标航向(爪子动作角) */
static float      s_field_hdg;    /* 本趟钉住的场地航向, 零偏结束后再钉一次 */
static uint8_t    s_strafe_fix;   /* 1 = 横移到位后补一次航向 */
static float      s_hdg_lock;     /* 横移开始时的航向 */
static uint16_t   s_lock_step;
static uint8_t    s_lock_pt;
static uint8_t    s_lock_valid;

static int16_t gc_iabs(int16_t v) { return (v < 0) ? (int16_t)(-v) : v; }

/* 段方向: 场地坐标系, 0=+X 90=+Y 180=-X 270=-Y (逆时针为正) */
static float gc_seg_dir(int16_t x0, int16_t y0, int16_t x1, int16_t y1)
{
  return atan2f((float)(y1 - y0), (float)(x1 - x0)) * (180.0f / 3.14159265f);
}

/* 车摆在启停区时, 车头在场地系里的绝对航向 */
static float gc_boot_heading(int16_t sx, int16_t sy)
{
  if ((gc_iabs((int16_t)(sx - GC_STOP1_X)) <= GC_STOP_MATCH_TOL) &&
      (gc_iabs((int16_t)(sy - GC_STOP1_Y)) <= GC_STOP_MATCH_TOL)) return GC_STOP1_TH;

  if ((gc_iabs((int16_t)(sx - GC_STOP2_X)) <= GC_STOP_MATCH_TOL) &&
      (gc_iabs((int16_t)(sy - GC_STOP2_Y)) <= GC_STOP_MATCH_TOL)) return GC_STOP2_TH;

  return GC_STOP1_TH;     /* 兜底 */
}

/* 该动作到站后爪子要对的朝向; 返回 0 = 本动作不需要转爪子 */
static uint8_t gc_claw_angle(uint8_t act, float *ang)
{
  switch (act)
  {
  case ACT_RAW:   *ang = GC_ANGLE_RAW;   return 1u;
  case ACT_ROUGH: *ang = GC_ANGLE_ROUGH; return 1u;
  case ACT_TMP:   *ang = GC_ANGLE_TMP;   return 1u;
  case ACT_QR:
    /* 普通车头: 90, 右侧朝东. 启停区1掉过头: 进站航向 270, 扫码器仍朝东. */
    *ang = chassis_nose_reversed() ? GC_STOP1_TH : GC_ANGLE_QR;
    return 1u;
  default:                               return 0u;
  }
}

/* 角度归一到 (-180,180] */
static float gc_wrap180(float a)
{
  while (a >   180.0f) a -= 360.0f;
  while (a <= -180.0f) a += 360.0f;
  return a;
}

/* 读 chassis 当前(场地系)航向 */
static float gc_head_now(void)
{
  float x, y, th;

  chassis_get_pose(&x, &y, &th);
  return th;
}

/**
 * @brief 路径执行器: 每 1ms 推一拍(非阻塞)
 * @note  IDLE -> DELAY -> (TURN -> MOVE)*n -> CLAW -> 下一步
 *        · 路网段: 先原地转到本段方向, 差进 1° 同一拍直接平移, 不边走边转
 *        · 接入段/驶出段: 由 GC_ACCESS_STRAFE 决定是否直接横挪
 *        · 停靠后按动作码把爪子转到指定角度
 */
static void gc_run_step(TickType_t now)
{
  int16_t last, cnt, x0, y0, x1, y1;
  uint8_t is_acc, is_ext, strafe;
  float   ang;

  /* ---------- 1) 有新计划? 行驶中不换折线 ---------- */
  if (s_ex == EX_IDLE)
  {
    uint16_t seq;

    (void)PathPlan_PublishPending();          /* 只有空闲才把备用折线换上来 */
    seq = PathPlan_GetPlanSeq();
    if ((seq != s_seq_seen) && (PathPlan_GetStepCount() > 0))
    {
      if (!chassis_gyro_ok())
      {
        return;                               /* 陀螺仍掉线: 不要开跑 */
      }
      s_seq_seen = seq;

      /* 用屏发来的起点(第0步第0点)把车钉进场地坐标系, 含陀螺偏置 */
      x0 = PathPlan_GetStepPointX(0, 0);
      y0 = PathPlan_GetStepPointY(0, 0);
      s_field_hdg = gc_boot_heading(x0, y0);
      /* 启停区1朝下进扫码点. 把左后/右后当成前轮, 物理右侧仍朝东, 不用掉头. */
      chassis_set_nose_reverse(s_field_hdg == GC_STOP1_TH);
      chassis_set_pose((float)x0, (float)y0, s_field_hdg);
      chassis_stop();
      HWT101_BiasStart();   /* 车已停稳: 进入手动获取零偏(FF AA A6 01 00) */

      s_step   = 0;
      s_pt     = 1;
      s_strafe_fix = 0u;
      s_lock_valid = 0u;
      /* 新任务: 清上一趟的计时定格, 让 t1 回到 0.0, 等开跑重新计 */
      s_t_run_end = 0u;
      s_t_show    = 0xFFFFFFFFu;
      s_t_wait = now + pdMS_TO_TICKS(GC_RUN_DELAY_MS);
      s_ex     = EX_DELAY;
    }
    return;
  }

  /* ---------- 2) 等 GC_RUN_DELAY_MS ---------- */
  if (s_ex == EX_DELAY)
  {
    if ((int32_t)(now - s_t_wait) >= 0)
    {
      float px, py, pth;

      if (!chassis_gyro_ok())
      {
        return;                               /* 掉线期间不出 DELAY */
      }
      HWT101_BiasEnd();   /* 要动电机了: 退出手动获取零偏(FF AA A6 04 00) */
      /* 车还没动. 掉过线就用当前位置重钉(不把位置钉回别的点);
       * 没掉线则只改偏置, 不清速度和目标. */
      if (!chassis_ready())
      {
        chassis_get_pose(&px, &py, &pth);
        chassis_set_pose(px, py, s_field_hdg);
      }
      else
      {
        chassis_pin_heading(s_field_hdg);
      }
      s_ex = EX_TURN;
      /* 车即将动: 计时起点 */
      s_t_run_start = now;
      s_timing      = 1u;
    }
    return;
  }

  /* ---------- 3) 边界保护 ---------- */
  last = (int16_t)(PathPlan_GetStepCount() - 1);
  if ((last < 0) || (s_step > (uint16_t)last)) { s_ex = EX_IDLE; chassis_stop(); return; }

  cnt = PathPlan_GetStepPointCount(s_step);
  if ((cnt < 2) || (s_pt < 1u) || (s_pt >= (uint8_t)cnt)) { s_ex = EX_CLAW; return; }

  /* ---------- 4) 子段看门狗 ---------- */
  if ((s_step != s_wd_step) || (s_pt != s_wd_pt))
  {
    s_wd_step = s_step;
    s_wd_pt   = s_pt;
    s_t_seg   = now;
  }
  if ((TickType_t)(now - s_t_seg) > pdMS_TO_TICKS(GC_MOVE_TIMEOUT_MS))
  {
    chassis_stop();
    /* 本序号记成已消费, 回到 IDLE 不会因为 plan_seq 还更大就再钉一次起点开跑 */
    s_seq_seen = PathPlan_GetPlanSeq();
    s_ex = EX_IDLE;
    PathPlan_SendEvent("ERR");
    return;
  }

  x0 = PathPlan_GetStepPointX(s_step, (int16_t)(s_pt - 1));
  y0 = PathPlan_GetStepPointY(s_step, (int16_t)(s_pt - 1));
  x1 = PathPlan_GetStepPointX(s_step, (int16_t)s_pt);
  y1 = PathPlan_GetStepPointY(s_step, (int16_t)s_pt);

  is_acc = (uint8_t)((s_step == 0u) && (s_pt == 1u));
  is_ext = (uint8_t)((s_step == (uint16_t)last) && (s_pt == (uint8_t)(cnt - 1)));
  strafe = (uint8_t)(((is_acc || is_ext) && (GC_ACCESS_STRAFE != 0)) ? 1u : 0u);

  /* ---------- 5) 转向 ---------- */
  if (s_ex == EX_TURN)
  {
    if (!strafe)
    {
      s_dir = gc_seg_dir(x0, y0, x1, y1);              /* 场地系绝对方向 */
      s_pre_on = 0u;                                   /* 新子段: 预转重新判断 */

      /* 原地转到本段方向. 差到 1° 以内同一拍就进平移,
       * 不等 headturn 到位(0.2° + 20ms), 转完不顿. */
      if (fabsf(gc_wrap180(s_dir - gc_head_now())) > GC_TURN_SKIP_DEG)
      {
        (void)chassis_headturn(s_dir);
        return;
      }
    }
    s_ex = EX_MOVE;
  }

  /* ---------- 6) 平移 ---------- */
  if (s_ex == EX_MOVE)
  {
    uint8_t arrived;

    /* 接入/驶出段横移: 开到路网点再停, 车心落在节点上.
     * 这段只有约 212mm, 提前 150mm 切下一段会在离出发点更近的地方就拐上直路.
     * 记住起步航向, 到位后再决定要不要补转. */
    if (strafe != 0u)
    {
      if ((s_lock_valid == 0u) || (s_lock_step != s_step) || (s_lock_pt != s_pt))
      {
        s_hdg_lock = gc_head_now();
        s_lock_step = s_step;
        s_lock_pt = s_pt;
        s_lock_valid = 1u;
        s_strafe_fix = 0u;
      }
      if (s_strafe_fix != 0u)
      {
        if (!chassis_headturn(s_hdg_lock)) return;
        s_strafe_fix = 0u;
        if ((s_pt + 1u) < (uint8_t)cnt)
        {
          s_pt++;
          s_ex = EX_TURN;
        }
        else
        {
          s_ex = EX_CLAW;
        }
        return;
      }
    }

    /* 直路提前切到下一点, 速度不归零. 方向变了就不开这个, 开到节点再原地转. */
    if ((strafe == 0u) && (GC_PASS_ENABLE != 0) && ((s_pt + 1u) < (uint8_t)cnt))
    {
      float px, py, pth, rem;

      chassis_get_pose(&px, &py, &pth);
      rem = sqrtf((x1 - px) * (x1 - px) + (y1 - py) * (y1 - py));
      if (rem < (float)GC_PASS_LOOKAHEAD_MM)
      {
        int16_t x2 = PathPlan_GetStepPointX(s_step, (int16_t)(s_pt + 1u));
        int16_t y2 = PathPlan_GetStepPointY(s_step, (int16_t)(s_pt + 1u));
        float   next_dir = gc_seg_dir(x1, y1, x2, y2);

        if (fabsf(gc_wrap180(next_dir - s_dir)) <= GC_TURN_SKIP_DEG)
        {
          s_pt++;
          s_ex = EX_TURN;
          return;
        }
      }
    }

    /* 进站预转: 只在本步最后一段、且该动作有爪子角度时启用.
     * 路口不走这里, 仍是原地转完再平移. */
    if ((GC_PREALIGN_ENABLE != 0) && (strafe == 0u) && (s_pre_on == 0u) &&
        (s_pt == (uint8_t)(cnt - 1)))
    {
      float ang;

      if (gc_claw_angle(PathPlan_GetStepAction(s_step), &ang) != 0u)
      {
        float dth = fabsf(gc_wrap180(ang - s_dir));

        if (dth >= GC_PREALIGN_MIN_DEG)
        {
          float px, py, pth, rem, trig;

          chassis_get_pose(&px, &py, &pth);
          rem  = sqrtf((x1 - px) * (x1 - px) + (y1 - py) * (y1 - py));
          trig = (dth <= 90.0f) ? (float)GC_PREALIGN_DEG90_MM
                                : (float)GC_PREALIGN_DEG180_MM;

          if (rem <= trig)
          {
            s_pre_on  = 1u;
            s_pre_ang = ang;
          }
        }
      }
    }

    if (s_pre_on != 0u)
    {
      arrived = chassis_move_to_heading((float)x1, (float)y1, s_pre_ang) ? 1u : 0u;
    }
    else
    {
      arrived = chassis_move_to((float)x1, (float)y1) ? 1u : 0u;
    }
    if (arrived == 0u) return;                            /* 还在走 */

    /* 横移到位后航向偏差仍大于 CH_TOL_DEG: 补一次转向, 再进下一段 */
    if (strafe != 0u)
    {
      float err = fabsf(gc_wrap180(s_hdg_lock - gc_head_now()));

      if (err > CH_TOL_DEG)
      {
        s_strafe_fix = 1u;
        (void)chassis_headturn(s_hdg_lock);
        return;
      }
    }

    if ((s_pt + 1u) < (uint8_t)cnt)
    {
      s_pt++;
      s_ex = EX_TURN;
    }
    else
    {
      s_ex = EX_CLAW;        /* 本步最后一个点 -> 去做爪子动作 */
    }
    return;
  }

  /* ---------- 7) 爪子角度 ---------- */
  if (s_ex == EX_CLAW)
  {
    if (gc_claw_angle(PathPlan_GetStepAction(s_step), &ang))
    {
      if (!chassis_headturn(ang)) return;        /* 还在转爪子 */
    }

    s_step++;
    s_pt = 1;

    if (s_step > (uint16_t)last)
    {
      s_ex = EX_IDLE; chassis_stop();          /* 全部跑完 -> 复位 */
      if (s_timing) { s_t_run_end = now; s_timing = 0u; }  /* 计时终点(定格) */
    }
    else
    {
      s_ex = EX_TURN;
    }
  }
}

#endif /* BRINGUP_MODE == 2 */

/* 注: BRINGUP_MODE / 表已上移到文件头(USER CODE PD / Variables),
 *     因为命令层(现在在 defaultTask 里)要用到它们。 */

/* ==================== t1 计时显示(两种模式共用) ====================
 * 需求(2026-12): 陀螺航向 与 路径节点串 显示均已测试完成, 关掉;
 *   t1 只显示"从车开始动 -> 回到出发点"的耗时(秒, 一位小数).
 * 计时起点: EX_DELAY 结束车将动那一拍(s_t_run_start);
 * 计时终点: 整套任务跑完回 EX_IDLE 那一拍(s_t_run_end, 定格).
 * 刷新 10Hz, 与原来航向刷新节拍一致. */
/* 注: s_t_theta / s_t_show 的定义已上移到 USER CODE Variables 区(靠前), 供 EX 段先用 */

/* 把毫秒耗时格式化成 "秒.十分位" 文本(如 12345ms -> "12.3") */
static void gc_show_elapsed(uint32_t ms)
{
  char     out[16];
  char    *p = out;
  uint32_t sec, tenth;

  sec   = ms / 1000u;
  tenth = (ms % 1000u) / 100u;      /* 0~9, 一位小数, 截断 */
  /* 手动把 sec 转十进制字符串(工程里无 sprintf) */
  {
    char     tmp[12];
    uint8_t  n = 0;
    uint32_t v = sec;

    if (v == 0u)
    {
      tmp[n++] = '0';
    }
    else
    {
      while ((v > 0u) && (n < (uint8_t)sizeof(tmp)))
      {
        tmp[n++] = (char)('0' + (v % 10u));
        v /= 10u;
      }
    }
    while (n > 0u) { *p++ = tmp[--n]; }   /* 反转输出 */
  }
  *p++ = '.';
  *p++ = (char)('0' + tenth);
  *p   = '\0';

  PathPlan_SendText(out);
}

static void gc_theta_tick(void)
{
  uint32_t now = HAL_GetTick();
  uint32_t ms;
  uint32_t shown;

  if ((uint32_t)(now - s_t_theta) < 100u) return;   /* 固定 100ms 节拍 */
  s_t_theta = now;

  /* ERR 等事件刚上屏时, 保持窗口内不刷计时, 让操作者看清故障文本 */
  if ((int32_t)(now - PathPlan_GetLastEventTick()) < (int32_t)GC_PATH_HOLD_MS) return;

  /* 计时中: 显示实时耗时; 跑完: 显示定格值; 从没跑过: 显示 0.0 */
  if (s_timing)          ms = (uint32_t)(now - s_t_run_start);
  else if (s_t_run_end)  ms = (uint32_t)(s_t_run_end - s_t_run_start);
  else                   ms = 0u;

  /* 只在"分位(0.1s)变化"时才发, 10Hz 足够, 避免每拍刷屏 */
  shown = ms / 100u;
  if (shown != s_t_show)
  {
    s_t_show = shown;
    gc_show_elapsed(ms);
  }
}

#if (BRINGUP_MODE == 1)

static float ch_abs_f(float v) { return (v < 0.0f) ? -v : v; }

/**
 * @brief 开环直走测试: 4 轮同速前进, 走满 STRAIGHT_MM 后停
 * @note  完全不经过 chassis 的 PID 与陀螺, 用来验证:
 *        脉冲输出 / DIR 极性 / 脉冲计数 / 步距换算(13.581 步/mm)。
 *        vy=0, 所以 MECANUM_FLIP_Y、TURN_FLIP 不影响本测试。
 */
void StartChassisTask(void *argument)
{
  TickType_t last = xTaskGetTickCount();
  float w[4];
  float dist_mm = 0.0f;
  int32_t prev[4] = { 0, 0, 0, 0 };
  uint8_t done = 0;
  uint8_t i;

  (void)argument;

  Mecanum_Inverse(STRAIGHT_SPEED_MM_S, 0.0f, 0.0f, w);
  for (i = 0; (i < 30) && !chassis_ready(); ++i) osDelay(100);
  osDelay(3000);
  for (;;)
  {
    if (!done)
    {
      int32_t st[4];
      float d = 0.0f;

      /* 1) 下发 4 轮同速 */
      Stepper_SetWheelSpeedAll(w);

      /* 2) 脉冲 -> 累计里程(取绝对值, 某轮方向反了也能正常停) */
      Stepper_GetStepsAll(st);
      for (i = 0; i < MECANUM_NUM; ++i) {
        d += ch_abs_f((float)(st[i] - prev[i]));
        prev[i] = st[i];
      }
      dist_mm += (d * 0.25f) / MECANUM_STEPS_PER_MM;

      if (dist_mm >= STRAIGHT_MM) {
        Stepper_StopAll();
        done = 1;
      }
    }

    /* 只用于刷新 g_chassis_dbg(steps / w_meas); state=IDLE 时不会产生运动 */
    chassis_tick();

    vTaskDelayUntil(&last, pdMS_TO_TICKS(1));
  }
}

#else  /* ================= BRINGUP_MODE == 2: 闭环航点 ================= */

/**
 * @brief 1ms 底盘控制环(纯控制, 不含任何命令逻辑)
 * @note  对齐 Robot 的分层: 本任务只做 tick -> 轮速 -> 步频,
 *        航点编排在 defaultTask。★ 这里绝不允许出现阻塞调用
 *        (printf / HAL_Delay / osDelay), 否则 1ms 节拍照样崩掉。
 */
void StartChassisTask(void *argument)
{
  TickType_t last;
  float w[MECANUM_NUM];

  (void)argument;

  last = xTaskGetTickCount();

  for (;;)
  {
    /* ① 梯形规划 -> vx,vy,omega -> 麦轮逆解 */
    chassis_tick();

    /* ② 输出 4 轮轮速(mm/s) */
    chassis_get_wheel_speed(w);

    /* ③ 轮速 -> 步频 -> PWM 脉冲 */
    Stepper_SetWheelSpeedAll(w);

    vTaskDelayUntil(&last, pdMS_TO_TICKS(1));
  }
}

#endif /* BRINGUP_MODE */

/**
 * @brief 陀螺仪任务: HWT101CT(USART3) 初始化 -> 每 1ms 喂 yaw/角速度给底盘
 * @note  HWT101 直接输出航向角, 不再需要积分/零漂校准; 场地系对齐靠 chassis 的 yaw_off
 */
void StartGyroTask(void *argument)
{
  TickType_t last;
  uint8_t    ok_old;

  (void)argument;

  /* HWT101CT 在 USART3(PB10=TX / PB11=RX), 115200 8N1, 200Hz 主动回传。
   * HWT101_Init 内部: 开中断接收 -> 等首帧(<=200ms) -> 解锁 -> CALIYAW 归零 -> 500ms,
   * 共约 1s(阻塞), 所以放在任务里做。 */
  HWT101_Init(&huart3);

  /* 这里只记录在不在线. ready 要等 chassis_set_pose 钉好航向才放开;
   * 掉线由 chassis_set_gyro_status 停车并清 ready. */
  ok_old = HWT101_IsOnline() ? 1u : 0u;
  chassis_set_gyro_status(ok_old != 0u);

  last = xTaskGetTickCount();

  for (;;)
  {
    /* 1) 1ms 维护: 半帧超时复位 + 离线判定 */
    HWT101_Tick();

    /* 2) 把最新角度/角速度喂给底盘(chassis 内 yaw_off 负责场地系对齐) */
    chassis_feed_yaw(HWT101_GetYaw());
    chassis_feed_yaw_rate(HWT101_GetYawRate());

    /* 3) 在线状态变化时才通知底盘(避免每拍抖动) */
    {
      uint8_t ok = HWT101_IsOnline() ? 1u : 0u;

      if (ok != ok_old)
      {
        ok_old = ok;
        chassis_set_gyro_status(ok != 0u);
      }
    }

    /* 4) 严格 1ms 节拍 */
    vTaskDelayUntil(&last, pdMS_TO_TICKS(1));
  }
}


/**
  * @brief 栈溢出钩子(FreeRTOSConfig.h 里 configCHECK_FOR_STACK_OVERFLOW = 2)
  * @note  溢出时死在这里; 打断点看形参 pcTaskName 就知道是哪个任务。
  */
void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
  (void)xTask;
  (void)pcTaskName;
  taskDISABLE_INTERRUPTS();
  for (;;)
  {
  }
}

/* USER CODE END Application */

