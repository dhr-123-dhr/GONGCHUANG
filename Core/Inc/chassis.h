/**
 * @file    chassis.h
 * @brief   底盘控制层: 世界坐标 -> 车体速度 -> 4 轮轮速
 *
 * 结构(两条并联支路 + 一个运动学混解, 不是级联, 里面没有任何 PID):
 *
 *   (tx,ty) --[位置闭环 + 梯形速度规划]--> vx,vy --+
 *                                                  +--> 麦轮逆解 --> w[4] --> 步频
 *   yaw     --[角度闭环 + 梯形角速度规划]--> omega -+
 *
 * 说明:
 *   - 两条支路都是"位置/角度闭环 + 梯形限速":
 *       目标速度 = min(V_MAX, sqrt(2*A*剩余距离))   <- 减速斜边
 *       每拍变化量被 A*dt 夹住                      <- 加速斜边
 *     所以起步是匀加速、到点是匀减速, 结构上不会冲过头(PC 仿真已验:
 *     500mm 停在 +0.90mm, 从未越过目标)。短距离会自动退化成三角形。
 *   - 陀螺仪是唯一真反馈: 平移时锁车头(theta_t 固定在起始值),
 *     转向时闭环转到目标角度; 角度全部来自 MPU6050 实测 yaw。
 *   - 没有编码器: 位置是"发出的脉冲"推算值(开环), 梯形能保证
 *     "不该冲过头", 但纠正不了打滑/丢步。
 *   - omega 输出 rad/s(给逆解/里程计), 内部规划状态 omega_dps 是 deg/s。
 *   - 1ms 调用一次 chassis_tick(); 输出用 chassis_get_wheel_speed()。
 */
#ifndef __CHASSIS_H
#define __CHASSIS_H

#include <stdint.h>
#include <stdbool.h>
#include "mecanum.h"

/* ================= 可调参数(只改这一段) ================= */

/* ---- 平移: 梯形速度规划(匀加速 -> 匀速 -> 匀减速) ---- */
#define CH_V_MAX_MM        600.0f    /* 匀速段最高速度 mm/s(700 丢步, 降回600; 需同步 MECANUM_WHEEL_MAX_MM_S 与 STEPPER_MAX_STEP_S) */
#define CH_A_MAX_MM       1000.0f    /* 加/减速度 mm/s^2. 900mm 直道上留出匀速段 */
#define CH_V_MIN_MM         25.0f    /* 起步速度: 跳过步进低速死区(对齐 Robot 的 MIN_SPEED) */
#define CH_TOL_MM            0.3f    /* 平移到位容差 mm(0.3mm≈4 步; 1.0mm 会让每段多留 0.9mm 残差) */

/* ---- 转向 / 平移锁车头: 角度闭环(原地转向用梯形规划, 锁车头用线性比例) ---- */
#define CH_W_MAX_DPS        80.0f    /* 原地转向/边走边转最高角速度 deg/s: 轮速附加量约 3.8mm/s
                                      * 每 deg/s, 80°/s 约 306mm/s; 90°/s 已顶到纯转向的
                                      * MECANUM_WHEEL_MAX_MM_S(350) 上限, 所以留在这里 */
#define CH_W_MIN_DPS         5.0f    /* 转向起步角速度 deg/s(对齐 Robot) */
#define CH_W_HOLD_DPS       25.0f    /* 平移锁车头的纠偏上限 deg/s  */
#define CH_HOLD_KP           4.0f    /* 平移锁车头比例增益 1/s(立即响应, 抗扰动用) */
/* 锁航向阻尼: omega = KP*e_th - KD*yaw_rate.
 * KD 必须够大才能压住"原地转剩 1° 切平移"(e_th≈1°, yaw_rate≈14°/s)那一刻的角速度:
 *   KP*1=4; 要 PD 输出<=0(开始刹车) 需 KD>=4/14≈0.29. 旧值 0.05 时输出仍 +3.3 刹不住.
 * 0.05 太小=纯 P 无阻尼, 转向收尾会来回摆. 取 0.30 起步, 台架按尾巴收敛再微调. */
#define CH_HOLD_KD           0.40f
#define CH_A_ROT_DPS2      120.0f    /* 角加速度 deg/s^2 */
#define CH_TOL_DEG           0.2f    /* 角度到位容差 deg(别给 0.1: 实车陀螺 yaw 抖动 ±0.05~0.1°) */
#define CH_MOVEH_TOL_DEG     1.0f    /* 边走边转时的航向容差 deg(到站后爪子精对准仍用 CH_TOL_DEG) */
/* 边走边转时的角速度上限: 比原地转向低, 给平移留出轮速预算.
 * 80°/s 时转向分量约 306mm/s, 会把平移压到 ~45mm/s(拐角几乎停住);
 * 60°/s 时约 230mm/s, 平移还能保持 ~120mm/s, 过弯更连贯. */
#define CH_MOVEH_W_MAX_DPS  60.0f

/* ---- 速度矢量限幅(过弯不停车) ----
 * 每个控制拍限制"速度矢量"的变化量, 而不是只限幅值。
 * 这样目标方向从 +X 切到 +Y 时速度会连续旋转; 否则 ch_trap 只看新方向上的
 * 投影(≈0), 会把速度直接归零再重加速, 拐角处必然顿一下。 */
#define CH_A_VEC_MM       1000.0f    /* 速度矢量每拍变化上限 mm/s^2(与 CH_A_MAX_MM 同量级) */

/* ---- 到位判定 ---- */
#define CH_ARRIVE_MS        20u      /* 连续满足多少拍(1ms/拍)才算到位 */

/* ---- 控制周期 ---- */
#define CH_TICK_DT           0.001f

/* ================= 状态与调试快照 ================= */
typedef enum {
    CHASSIS_IDLE = 0,
    CHASSIS_MOVING,
    CHASSIS_TURNING
} Chassis_State;

/* 无串口时用 Debugger Watch 观察这个结构体 */
typedef struct {
    float x, y, theta;              /* 推算位姿(世界系, mm/deg) */
    float x_t, y_t, theta_t;        /* 当前目标 */
    float vx, vy, omega;            /* 车体指令(omega: rad/s) */
    float omega_dps;                /* 航向环输出(deg/s, 直接看梯形形状) */
    float yaw_rate;                 /* 陀螺实测角速度(deg/s) */
    float wheel[MECANUM_NUM];       /* 4 轮轮速 mm/s(输出) */
    int32_t steps[MECANUM_NUM];     /* 累计脉冲 */
    float w_meas[MECANUM_NUM];      /* 脉冲反推轮速(标定用) */
    uint8_t state;
    uint8_t ready;
    uint8_t arrived;
    uint8_t gyro_ok;
    uint8_t heading_act;            /* 1 = 当前平移带目标航向(边走边转) */
    uint32_t ticks;
} Chassis_Debug;

extern Chassis_Debug g_chassis_dbg;

/* ================= 接口 ================= */
void  chassis_init(void);
bool  chassis_ready(void);
void  chassis_set_pose(float x_mm, float y_mm, float theta_deg);  /* theta_deg = 场地系绝对航向 */
/* 只改 yaw_off 和 theta, 不清速度/目标/状态. 陀螺重新在线后的 ready 仍要等 set_pose. */
void  chassis_pin_heading(float theta_deg);
bool  chassis_gyro_ok(void);
/* 启停区1: 左后/右后当作新的前轮, 车头仍用场地航向 270 朝扫码区开. */
void  chassis_set_nose_reverse(bool on);
bool  chassis_nose_reversed(void);

/* 陀螺仪注入(gyroTask 调用) */
void  chassis_feed_yaw(float yaw_deg);
void  chassis_feed_yaw_rate(float yaw_rate_dps);
void  chassis_set_gyro_status(bool ok);

/* 两个正交指令: 非阻塞, 返回 true 表示已到位 */
bool  chassis_move_to(float x_mm, float y_mm);
/* 平移的同时把车头转到 theta_deg(边走边转); 到位要求位置和航向都进容差 */
bool  chassis_move_to_heading(float x_mm, float y_mm, float theta_deg);
bool  chassis_headturn(float theta_deg);

void  chassis_stop(void);

/* 1ms 周期推进: 梯形规划 -> 逆解 -> 里程计 */
void  chassis_tick(void);

void  chassis_get_wheel_speed(float w[MECANUM_NUM]);
void  chassis_get_pose(float *x_mm, float *y_mm, float *theta_deg);
uint8_t chassis_get_state(void);

#endif /* __CHASSIS_H */
