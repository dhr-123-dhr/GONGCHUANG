/**
 * @file    chassis.c
 * @brief   底盘控制层实现(梯形速度规划, 无 PID)
 *
 * 每 1ms:
 *   1) 读脉冲 -> 实测轮速(标定/调试)
 *   2) 航向支路: 陀螺实测角度闭环 + 梯形角速度规划 -> omega
 *   3) 平移支路: 位置闭环 + 梯形速度规划 -> vx,vy
 *   4) 世界系 -> 车体系 -> 麦轮逆解 -> 轮速 ->(饱和等比缩放)
 *   5) 里程计积分(用受限后的车体系速度)
 */
#include "chassis.h"
#include "stepper.h"
#include <math.h>
#include <string.h>

#define CH_DEG2RAD   (MECANUM_PI / 180.0f)
#define CH_RAD2DEG   (180.0f / MECANUM_PI)

/* ================= 内部状态 ================= */
static struct {
    float x, y, theta;              /* 推算位姿 */
    float tx, ty, theta_t;          /* 目标 */
    float yaw_off;                  /* 场地航向 - 陀螺读数(由 chassis_set_pose 标定) */
    float vx, vy;                   /* 平移速度指令(世界系 mm/s) */
    float omega;                    /* 角速度指令(rad/s, 给逆解/里程计) */
    float omega_dps;                /* 角速度规划状态(deg/s) */
    float wheel[MECANUM_NUM];       /* 输出轮速 */
    Chassis_State state;
    bool  arrived;
    bool  ready;
    bool  gyro_ok;
    uint8_t heading_act;            /* 1 = 平移时带目标航向(边走边转) */
    volatile float yaw_rate;        /* 陀螺角速度 deg/s(gyroTask 写) */
    uint32_t hold_ms;               /* 到位计时(拍) */
    int32_t steps_prev[MECANUM_NUM];
    float w_meas[MECANUM_NUM];
    uint32_t ticks;
} s_ch;

Chassis_Debug g_chassis_dbg;

/* ================= 小工具 ================= */
static float ch_fabs(float v) { return (v < 0.0f) ? -v : v; }

/* 归一到 (-180, 180] */
static float ch_norm(float a)
{
    while (a >  180.0f) a -= 360.0f;
    while (a <= -180.0f) a += 360.0f;
    return a;
}

/**
 * @brief 距离域梯形速度规划(加速/匀速/减速 + 斜率限幅 + 起步死区跳过)
 * @param v      上一拍速度(带符号)
 * @param e      剩余误差(带符号), 与 v 同单位
 * @param e_tol  到位容差(进入后目标速度归零)
 * @param v_max  匀速段最高速度
 * @param a_max  加/减速度(梯形两条斜边的斜率)
 * @param v_min  起步速度下限(跳过步进/电机低速死区); 传 0 表示不要下限
 * @param dt     控制周期
 * @retval 本拍速度
 *
 * 减速判据 v <= sqrt(2*a*(剩余-容差)) 等价于"刹车距离 v^2/(2a) <= 剩余距离",
 * 所以只要误差单调收敛就绝不会冲过头; 短距离自动退化成三角形。
 * PC 仿真(500mm / V200 / A150 / tol1): 3.829s 停在 +0.90mm, 峰值 200, max|a|=150。
 *
 * v_min 只在"刹车曲线仍允许 v_min"时生效(即剩余 > v_min²/(2a) + tol),
 * 因此不会破坏上面的不超调约束。对齐 Robot 的 MIN_SPEED(起步 25mm/s)。
 */
static float ch_trap(float v, float e, float e_tol, float v_max,
                     float a_max, float v_min, float dt)
{
    float ae = ch_fabs(e);
    float dv_lim = a_max * dt;      /* 本拍允许的最大速度变化量 */
    float v_tgt, v_brake = 0.0f, dv;

    if (ae <= e_tol) {
        v_tgt = 0.0f;               /* 到位: 目标速度 0(靠斜率限幅平滑收住) */
    } else {
        v_brake = sqrtf(2.0f * a_max * (ae - e_tol));      /* 减速斜边 */
        v_tgt   = (v_brake < v_max) ? v_brake : v_max;     /* 匀速段上限 */
        if (e < 0.0f) v_tgt = -v_tgt;

        /* 反向前必须先过零: 步进层只在 |步频| < 16 时才换 DIR */
        if ((v * v_tgt) < 0.0f) v_tgt = 0.0f;
    }

    /* 加速/减速斜边: 每拍变化量不超过 a*dt */
    dv = v_tgt - v;
    if (dv >  dv_lim) dv =  dv_lim;
    if (dv < -dv_lim) dv = -dv_lim;
    v += dv;

    /* 起步跳过低速死区: 每拍只能加 a*dt, 从 0 爬到 25mm/s 要 0.25s,
     * 这段时间步进根本不出脉冲(硬件极限 1.18mm/s)。所以这里直接抬到 v_min。
     * 条件 v_brake > v_min 保证"抬上去也一定刹得住"。 */
    if ((ae > e_tol) && (v_min > 0.0f) && (v_brake > v_min) && (ch_fabs(v) < v_min)) {
        v = (e < 0.0f) ? -v_min : v_min;
    }

    return v;
}

/**
 * @brief 按 a_max 把速度平滑收到 0(转向时卸掉线速度用, 不硬切)
 */
static float ch_ramp0(float v, float a_max, float dt)
{
    float dv = a_max * dt;
    if (v >  dv) return v - dv;
    if (v < -dv) return v + dv;
    return 0.0f;
}

static void dbg_sync(void);

/* ================= 初始化 ================= */
void chassis_init(void)
{
    memset(&s_ch, 0, sizeof(s_ch));

    s_ch.state   = CHASSIS_IDLE;
    s_ch.ready   = false;
    s_ch.gyro_ok = false;
    s_ch.arrived = true;

    dbg_sync();
}

/* ================= 位姿 / 陀螺仪 ================= */
void chassis_set_pose(float x_mm, float y_mm, float theta_deg)
{
    s_ch.x = x_mm;
    s_ch.y = y_mm;

    /* ★ 关键: 陀螺读数在上电时刻是 0(相对量), 而这里的 theta_deg 是
     *   "场地坐标系里的绝对航向"。记下两者之差作为偏置, 之后 chassis_feed_yaw()
     *   会把它加回去, 于是 s_ch.theta 始终是场地系航向 ——
     *   路网坐标就可以原样喂给 chassis_move_to(), 不需要任何坐标变换。 */
    /* 注意: s_ch.theta 本身就是 "陀螺 + 旧偏置", 必须先还原出陀螺原始读数,
     *       否则第二次调用会把旧偏置减两次 -> theta 跳变 -> 航向环跑飞 */
    s_ch.yaw_off = ch_norm(theta_deg - (s_ch.theta - s_ch.yaw_off));
    s_ch.theta   = ch_norm(theta_deg);

    s_ch.tx = x_mm;
    s_ch.ty = y_mm;
    s_ch.theta_t = s_ch.theta;

    s_ch.vx = s_ch.vy = 0.0f;
    s_ch.omega = s_ch.omega_dps = 0.0f;
    s_ch.hold_ms = 0;
    s_ch.arrived = true;
    s_ch.heading_act = 0u;

    dbg_sync();
}

void chassis_feed_yaw(float yaw_deg)
{
    if (s_ch.gyro_ok) {
        /* + yaw_off: 把"上电为 0 的陀螺读数"换算成"场地系绝对航向" */
        s_ch.theta = ch_norm(yaw_deg + s_ch.yaw_off);
    }
}

void chassis_feed_yaw_rate(float yaw_rate_dps)
{
    s_ch.yaw_rate = yaw_rate_dps;
}

/**
 * @brief 陀螺仪就绪状态
 * @param ok true = 校准完成可用; false = 芯片不可用(退化用 omega 积分航向)
 * @note  两种情况都会放开 ready, 否则整车永远不动。
 */
void chassis_set_gyro_status(bool ok)
{
    s_ch.gyro_ok = ok;
    s_ch.ready   = true;
}

bool chassis_ready(void)
{
    return s_ch.ready;
}

/* ================= 指令 ================= */
bool chassis_move_to(float x_mm, float y_mm)
{
    if (!s_ch.ready) return false;

    /* 目标变了(或从其它模式切过来) -> 重新起一段 */
    if ((s_ch.state != CHASSIS_MOVING) ||
        (s_ch.heading_act != 0u) ||
        (ch_fabs(x_mm - s_ch.tx) > 0.5f) ||
        (ch_fabs(y_mm - s_ch.ty) > 0.5f))
    {
        s_ch.tx = x_mm;
        s_ch.ty = y_mm;
        s_ch.theta_t = s_ch.theta;      /* 锁定当前航向, 平移过程中纠偏 */
        s_ch.heading_act = 0u;

        s_ch.state   = CHASSIS_MOVING;
        s_ch.arrived = false;
        s_ch.hold_ms = 0;

        /* 注意: 这里不清零 vx/vy。保留当前速度让梯形自己过渡,
         * 否则中途换航点会变成硬急停(步进丢步); 反向由 ch_trap 先过零保证。 */
    }

    return s_ch.arrived;
}

/**
 * @brief 边平移边把车头转到 theta_deg(边走边转)
 * @note  语义与 chassis_move_to 一致: 发起-查询、重复传同一目标不重置。
 *        到位要求"位置进 CH_TOL_MM + 速度足够小 + 航向进 CH_MOVEH_TOL_DEG"。
 *        位置已到但航向没到时, 线速度清零、原地把剩余角度转完。
 */
bool chassis_move_to_heading(float x_mm, float y_mm, float theta_deg)
{
    float th;

    if (!s_ch.ready) return false;

    th = ch_norm(theta_deg);

    if ((s_ch.state != CHASSIS_MOVING) ||
        (s_ch.heading_act == 0u) ||
        (ch_fabs(x_mm - s_ch.tx) > 0.5f) ||
        (ch_fabs(y_mm - s_ch.ty) > 0.5f) ||
        (ch_fabs(ch_norm(th - s_ch.theta_t)) > 0.1f))
    {
        s_ch.tx = x_mm;
        s_ch.ty = y_mm;
        s_ch.theta_t = th;              /* 目标航向 = 本段方向 */
        s_ch.heading_act = 1u;

        s_ch.state   = CHASSIS_MOVING;
        s_ch.arrived = false;
        s_ch.hold_ms = 0;

        /* 与 chassis_move_to 一样, 不清零 vx/vy, 让速度平滑过渡 */
    }

    return s_ch.arrived;
}

bool chassis_headturn(float theta_deg)
{
    if (!s_ch.ready) return false;

    if ((s_ch.state != CHASSIS_TURNING) ||
        (ch_fabs(ch_norm(theta_deg - s_ch.theta_t)) > 0.1f))
    {
        s_ch.theta_t = ch_norm(theta_deg);
        s_ch.heading_act = 0u;          /* 原地转向: 取消边走边转的航向跟随 */

        s_ch.state   = CHASSIS_TURNING;
        s_ch.arrived = false;
        s_ch.hold_ms = 0;

        /* 线速度由 chassis_tick 的 TURNING 分支用 ch_ramp0 平滑卸到 0 */
    }

    return s_ch.arrived;
}

void chassis_stop(void)
{
    s_ch.state = CHASSIS_IDLE;
    s_ch.arrived = false;
    s_ch.hold_ms = 0;
    s_ch.heading_act = 0u;

    /* 急停: 速度直接清零(步进层的 STEPPER_MAX_DELTA_STEP_S 会兜住, 最多多走几 mm) */
    s_ch.vx = s_ch.vy = 0.0f;
    s_ch.omega = s_ch.omega_dps = 0.0f;

    memset(s_ch.wheel, 0, sizeof(s_ch.wheel));
    dbg_sync();
}

/* ================= 查询 ================= */
void chassis_get_wheel_speed(float w[MECANUM_NUM])
{
    uint8_t i;
    if (w == 0) return;
    for (i = 0; i < MECANUM_NUM; ++i) w[i] = s_ch.wheel[i];
}

void chassis_get_pose(float *x_mm, float *y_mm, float *theta_deg)
{
    if (x_mm)      *x_mm = s_ch.x;
    if (y_mm)      *y_mm = s_ch.y;
    if (theta_deg) *theta_deg = s_ch.theta;
}

uint8_t chassis_get_state(void)
{
    return (uint8_t)s_ch.state;
}

/* ================= 1ms 控制环 ================= */
void chassis_tick(void)
{
    const float dt = CH_TICK_DT;

    float ex = 0.0f, ey = 0.0f, edist = 0.0f;
    float e_th = 0.0f, omega_dps = 0.0f, omega = 0.0f;
    float vx = 0.0f, vy = 0.0f;
    float vx_b, vy_b, cs, sn, wmax, k, vx_w, vy_w;
    float theta;                        /* 本拍快照(gyroTask 会改 s_ch.theta) */
    float w[MECANUM_NUM];
    uint8_t i;
    uint8_t heading_ok;

    s_ch.ticks++;

    /* ---- 0) 脉冲 -> 实测轮速(标定/调试用) ---- */
    for (i = 0; i < MECANUM_NUM; ++i) {
        int32_t st = Stepper_GetSteps(i);
        int32_t d  = st - s_ch.steps_prev[i];
        s_ch.steps_prev[i] = st;
        s_ch.w_meas[i] = ((float)d / MECANUM_STEPS_PER_MM) / dt;
    }

    if (!s_ch.ready || (s_ch.state == CHASSIS_IDLE)) {
        s_ch.vx = s_ch.vy = 0.0f;
        s_ch.omega = s_ch.omega_dps = 0.0f;
        memset(s_ch.wheel, 0, sizeof(s_ch.wheel));
        dbg_sync();
        return;
    }

    /* 快照: gyroTask 优先级更高, 随时可能改 theta/yaw_rate */
    theta = s_ch.theta;

    /* ---- 1) 航向支路 ----
     * e_th 用的是陀螺实测的绝对航向, 本质是位置闭环。
     * 两种性质不同的任务要分开:
     *   TURNING(原地转向)   : 轨迹跟踪 -> 用梯形, 平滑、不超调
     *   其它(平移锁车头/静止): 抗扰动   -> 用线性比例, 立即响应
     *     注意: ch_trap 每拍只允许变 A*dt=0.09deg/s, 抗扰时会有 ~100ms 滞后,
     *           实测表现就是"锁不住车头"(旧版 pid_update 的 P 项就是线性比例)。 */
    e_th = ch_norm(s_ch.theta_t - theta);

    if (s_ch.state == CHASSIS_TURNING)
    {
        omega_dps = ch_trap(s_ch.omega_dps, e_th, CH_TOL_DEG,
                            CH_W_MAX_DPS, CH_A_ROT_DPS2, CH_W_MIN_DPS, dt);
    }
    else if ((s_ch.state == CHASSIS_MOVING) && (s_ch.heading_act != 0u) &&
             (ch_fabs(e_th) > CH_MOVEH_TOL_DEG))
    {
        /* 边走边转: 航向误差大时用梯形把车头转过去, 与平移并行.
         * 角速度上限用 CH_MOVEH_W_MAX_DPS(低于原地转向), 避免把轮速预算吃光 */
        omega_dps = ch_trap(s_ch.omega_dps, e_th, CH_MOVEH_TOL_DEG,
                            CH_MOVEH_W_MAX_DPS, CH_A_ROT_DPS2, CH_W_MIN_DPS, dt);
    }
    else
    {
        float t = CH_HOLD_KP * e_th;

        if (t >  CH_W_HOLD_DPS) t =  CH_W_HOLD_DPS;
        if (t < -CH_W_HOLD_DPS) t = -CH_W_HOLD_DPS;
        omega_dps = t;
    }
    s_ch.omega_dps = omega_dps;
    omega = omega_dps * CH_DEG2RAD;     /* rad/s: 逆解与里程计都用它 */

    if (s_ch.state == CHASSIS_MOVING)
    {
        ex = s_ch.tx - s_ch.x;
        ey = s_ch.ty - s_ch.y;
        edist = sqrtf(ex * ex + ey * ey);

        if (edist > 1e-3f) {
            float dirx = ex / edist;
            float diry = ey / edist;
            /* 用当前"速度大小"作为梯形规划的起点, 而不是它在新方向上的投影。
             * 投影在过弯时会近似为 0, 会把速度直接归零; 用速度大小则能带着
             * 速度进入下一段, 方向由下面的矢量限幅平滑旋转过去。 */
            float v_now = sqrtf(s_ch.vx * s_ch.vx + s_ch.vy * s_ch.vy);
            float v_new = ch_trap(v_now, edist, CH_TOL_MM,
                                  CH_V_MAX_MM, CH_A_MAX_MM, CH_V_MIN_MM, dt);
            float dvx = v_new * dirx - s_ch.vx;
            float dvy = v_new * diry - s_ch.vy;
            float dv  = sqrtf(dvx * dvx + dvy * dvy);
            float dv_lim = CH_A_VEC_MM * dt;

            /* 速度矢量限幅: 目标方向突变时让速度方向连续旋转(过弯不停车) */
            if (dv > dv_lim) {
                float k = dv_lim / dv;
                dvx *= k;
                dvy *= k;
            }
            s_ch.vx += dvx;
            s_ch.vy += dvy;
        } else {
            s_ch.vx = s_ch.vy = 0.0f;
        }
        vx = s_ch.vx;
        vy = s_ch.vy;

        /* 航向是否也算到位: 普通平移不看航向; 边走边转要求进 CH_MOVEH_TOL_DEG */
        heading_ok = (uint8_t)(((s_ch.heading_act == 0u) ||
                                (ch_fabs(e_th) <= CH_MOVEH_TOL_DEG)) ? 1u : 0u);

        /* 到位: 位置进容差 + 速度收到 1mm/s 以下 + (边走边转时)航向进容差 */
        if ((edist < CH_TOL_MM) && ((ch_fabs(vx) + ch_fabs(vy)) < 1.0f) &&
            (heading_ok != 0u)) {
            if (s_ch.hold_ms < 0xFFFFFFFFu) s_ch.hold_ms++;
            if (s_ch.hold_ms >= CH_ARRIVE_MS) {
                s_ch.arrived = true;
                vx = vy = 0.0f;
                s_ch.vx = s_ch.vy = 0.0f;
            }
        } else {
            s_ch.hold_ms = 0;

            /* 位置已到、速度已小, 但航向还没转到位: 停止平移, 原地补转 */
            if ((edist < CH_TOL_MM) && ((ch_fabs(vx) + ch_fabs(vy)) < 1.0f) &&
                (heading_ok == 0u)) {
                vx = vy = 0.0f;
                s_ch.vx = s_ch.vy = 0.0f;
            }
        }
    }
    else /* CHASSIS_TURNING: 原地转, 先把线速度平滑卸到 0 */
    {
        float vm = sqrtf(s_ch.vx * s_ch.vx + s_ch.vy * s_ch.vy);
        if (vm > 0.0f) {
            k = ch_ramp0(vm, CH_A_MAX_MM, dt) / vm;
            s_ch.vx *= k;
            s_ch.vy *= k;
        }
        vx = s_ch.vx;
        vy = s_ch.vy;

        if ((ch_fabs(e_th) < CH_TOL_DEG) && (ch_fabs(omega_dps) < 1.0f)) {
            if (s_ch.hold_ms < 0xFFFFFFFFu) s_ch.hold_ms++;
            if (s_ch.hold_ms >= CH_ARRIVE_MS) {
                s_ch.arrived = true;
                omega_dps = 0.0f;
                s_ch.omega_dps = 0.0f;
                omega = 0.0f;
            }
        } else {
            s_ch.hold_ms = 0;
        }
    }

    /* ---- 2) 世界系 -> 车体系 ---- */
    cs = cosf(theta * CH_DEG2RAD);
    sn = sinf(theta * CH_DEG2RAD);
    vx_b =  vx * cs + vy * sn;
    vy_b = -vx * sn + vy * cs;

    /* ---- 3) 逆解 + 饱和等比缩放(不逐轮截断, 保住轨迹形状) ---- */
    Mecanum_Inverse(vx_b, vy_b, omega, w);

    wmax = 0.0f;
    for (i = 0; i < MECANUM_NUM; ++i) {
        float a = ch_fabs(w[i]);
        if (a > wmax) wmax = a;
    }
    if (wmax > MECANUM_WHEEL_MAX_MM_S) {
        k = MECANUM_WHEEL_MAX_MM_S / wmax;
        vx *= k; vy *= k; omega *= k;
        vx_b *= k; vy_b *= k;
        Mecanum_Inverse(vx_b, vy_b, omega, w);
    }

    /* ---- 4) 里程计: 用受限后的车体系速度积分 ---- */
    vx_w = vx_b * cs - vy_b * sn;
    vy_w = vx_b * sn + vy_b * cs;
    s_ch.x += vx_w * dt;
    s_ch.y += vy_w * dt;

    if (!s_ch.gyro_ok) {           /* 无陀螺: 用指令角速度(rad/s)积分航向 */
        s_ch.theta = ch_norm(theta + omega * CH_RAD2DEG * dt);
    }

    /* ---- 5) 状态更新 ---- */
    s_ch.vx = vx;
    s_ch.vy = vy;
    s_ch.omega = omega;
    for (i = 0; i < MECANUM_NUM; ++i) s_ch.wheel[i] = w[i];

    dbg_sync();
}

/* ================= 调试快照 ================= */
static void dbg_sync(void)
{
    uint8_t i;

    g_chassis_dbg.x = s_ch.x;
    g_chassis_dbg.y = s_ch.y;
    g_chassis_dbg.theta = s_ch.theta;

    g_chassis_dbg.x_t = s_ch.tx;
    g_chassis_dbg.y_t = s_ch.ty;
    g_chassis_dbg.theta_t = s_ch.theta_t;

    g_chassis_dbg.vx = s_ch.vx;
    g_chassis_dbg.vy = s_ch.vy;
    g_chassis_dbg.omega = s_ch.omega;
    g_chassis_dbg.omega_dps = s_ch.omega_dps;
    g_chassis_dbg.yaw_rate  = s_ch.yaw_rate;

    for (i = 0; i < MECANUM_NUM; ++i) {
        g_chassis_dbg.wheel[i]  = s_ch.wheel[i];
        g_chassis_dbg.steps[i]  = s_ch.steps_prev[i];
        g_chassis_dbg.w_meas[i] = s_ch.w_meas[i];
    }

    g_chassis_dbg.state   = (uint8_t)s_ch.state;
    g_chassis_dbg.ready   = s_ch.ready ? 1u : 0u;
    g_chassis_dbg.arrived = s_ch.arrived ? 1u : 0u;
    g_chassis_dbg.gyro_ok = s_ch.gyro_ok ? 1u : 0u;
    g_chassis_dbg.heading_act = s_ch.heading_act;
    g_chassis_dbg.ticks   = s_ch.ticks;
}
