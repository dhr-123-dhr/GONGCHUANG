/**
 * @file    mecanum.h
 * @brief   麦克纳姆轮(X 布局)运动学: 逆解 / 正解(纯数学, 不依赖任何硬件)
 *
 * 约定:
 *   - 车体坐标系: x 向前, y 向左, z 向上; omega 绕 z 轴(逆时针为正)
 *   - w[4] 为 4 个轮子"沿驱动方向"的线速度(mm/s), 正方向 = 前进
 *   - 轮子编号: [0]=左前LF [1]=右前RF [2]=左后LB [3]=右后RB
 *              与电机编号 M1/M2/M3/M4 一一对应
 *   - 几何参数 Lx(半轴距) / Ly(半轮距), 单位 mm
 *
 * X 布局逆解(不除以轮径, 直接输出轮缘线速度):
 *   vLF = vx - vy - (Lx+Ly)*omega
 *   vRF = vx + vy + (Lx+Ly)*omega
 *   vLB = vx + vy - (Lx+Ly)*omega
 *   vRB = vx - vy + (Lx+Ly)*omega
 *
 * 注: 若实测左右平移/自旋方向反了, 改 MECANUM_FLIP_Y / MECANUM_TURN_FLIP。
 */
#ifndef __MECANUM_H
#define __MECANUM_H

#include <stdint.h>

#define MECANUM_PI   3.14159265358979323846f

/* ---- 轮子编号 ---- */
#define MECANUM_LF   0   /* 左前 = M1 */
#define MECANUM_RF   1   /* 右前 = M2 */
#define MECANUM_LB   2   /* 左后 = M3 */
#define MECANUM_RB   3   /* 右后 = M4 */
#define MECANUM_NUM  4

/* ---- 车体几何(按实车改) ---- */
#define MECANUM_LX_MM             105.0f    /* 半轴距: 中心到前/后轮 */
#define MECANUM_LY_MM            115.0f    /* 半轮距: 中心到左/右轮 */
#define MECANUM_WHEEL_R_MM        37.5f    /* 麦轮半径 */

/* ---- 步进参数(轮速 <-> 步频换算) ---- */
#define MECANUM_STEPS_PER_REV   3200.0f    /* 200 步/圈 x 16 细分 */
#define MECANUM_STEPS_PER_MM    (MECANUM_STEPS_PER_REV / \
                                 (2.0f * MECANUM_PI * MECANUM_WHEEL_R_MM))

/* ---- 单轮线速度上限。500mm/s 约 6790 步/s, 16 位 ARR 仍够用 ---- */
#define MECANUM_WHEEL_MAX_MM_S   500.0f

/* ---- 极性(实测反了就改 -1.0f) ---- */
#define MECANUM_FLIP_Y        (1.0f)      /* 左右平移方向 */
#define MECANUM_TURN_FLIP     (1.0f)      /* 自旋方向 */

/**
 * @brief 运行时覆盖几何参数(不想改宏时用, 传 0 表示保持原值)
 */
void Mecanum_SetGeometry(float lx_mm, float ly_mm, float wheel_r_mm);

/**
 * @brief 逆解: 车体速度 -> 4 轮线速度
 * @param vx    车体系 x 速度 mm/s (前为正)
 * @param vy    车体系 y 速度 mm/s (左为正)
 * @param omega 车体系角速度 rad/s (逆时针为正)
 * @param w     输出, 长度 >= 4 的数组, 单位 mm/s
 */
void Mecanum_Inverse(float vx, float vy, float omega, float w[MECANUM_NUM]);

/**
 * @brief 正解: 4 轮线速度 -> 车体速度(里程计用)
 */
void Mecanum_Forward(const float w[MECANUM_NUM], float *vx, float *vy, float *omega);

#endif /* __MECANUM_H */
