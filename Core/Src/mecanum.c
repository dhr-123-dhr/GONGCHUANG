/**
 * @file    mecanum.c
 * @brief   麦克纳姆轮(X 布局)运动学实现
 */
#include "mecanum.h"

/* 运行时可覆盖的几何参数(默认来自宏) */
static float s_lx = MECANUM_LX_MM;
static float s_ly = MECANUM_LY_MM;
static float s_r  = MECANUM_WHEEL_R_MM;

void Mecanum_SetGeometry(float lx_mm, float ly_mm, float wheel_r_mm)
{
    if (lx_mm > 0.0f) s_lx = lx_mm;
    if (ly_mm > 0.0f) s_ly = ly_mm;
    if (wheel_r_mm > 0.0f) s_r = wheel_r_mm;
}

void Mecanum_Inverse(float vx, float vy, float omega, float w[MECANUM_NUM])
{
    float vyf = vy * MECANUM_FLIP_Y;                      /* 极性校正 */
    float k   = MECANUM_TURN_FLIP * (s_lx + s_ly) * omega; /* mm, 单位一致 */

    w[MECANUM_LF] = vx - vyf - k;
    w[MECANUM_RF] = vx + vyf + k;
    w[MECANUM_LB] = vx + vyf - k;
    w[MECANUM_RB] = vx - vyf + k;
}

void Mecanum_Forward(const float w[MECANUM_NUM], float *vx, float *vy, float *omega)
{
    if (w == 0) {
        if (vx)    *vx = 0.0f;
        if (vy)    *vy = 0.0f;
        if (omega) *omega = 0.0f;
        return;
    }

    /* 4 个方程 3 个未知数, 取等权最小二乘(与逆解严格互逆) */
    float vxf = (w[MECANUM_LF] + w[MECANUM_RF] + w[MECANUM_LB] + w[MECANUM_RB]) * 0.25f;
    float vyf = (-w[MECANUM_LF] + w[MECANUM_RF] + w[MECANUM_LB] - w[MECANUM_RB]) * 0.25f;
    float of  = (-w[MECANUM_LF] + w[MECANUM_RF] - w[MECANUM_LB] + w[MECANUM_RB]) /
                (4.0f * MECANUM_TURN_FLIP * (s_lx + s_ly));

    if (vx)    *vx    = vxf;
    if (vy)    *vy    = vyf * MECANUM_FLIP_Y;
    if (omega) *omega = of;

    (void)s_r; /* 线速度正/逆解不用轮径, 轮径只在"轮速->步频"换算里出现 */
}
