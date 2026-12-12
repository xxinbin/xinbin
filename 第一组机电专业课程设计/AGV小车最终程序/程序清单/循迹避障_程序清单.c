#include "headfile.h"

/*-------------------------------------------------------------------------------------------------------------------
 * 五路循迹 + 正前方超声波避障（STC8H8K64U / 逐飞库 V1.9.2 / 小车 PCB）
 *
 * 功能：
 *   五路 TCRT5000 循迹、PID 转向、站点停车、内外圈交替、
 *   HC-SR04 正前方避障、OLED 调参、EEPROM 保存参数。
 *
 * 引脚（与原理图一致，改线只改这一段）：
 *   PWMA = PWM3P_P24   TB6612 A 路调速        AIN1 = P2.5   AIN2 = P2.3
 *   PWMB = PWM4P_P26   TB6612 B 路调速        BIN1 = P2.7   BIN2 = P4.5
 *   SERVO= PWM6_P21    转向舵机（50Hz）        中位 1500us，范围 1000..2000us
 *   G1..G5 = P4.4 / P4.2 / P4.1 / P3.7 / P3.6  五路 TCRT5000
 *   TRIG = P1.6（K3 排针）  ECHO = P1.3（K4 排针）  HC-SR04，固定正前方，不转舵机
 *   LED  = P3.5（低电平亮） K1 = P1.0  K2 = P1.1
 *
 * 按键：
 *   K1 短按启动/停止，长按进入参数菜单；
 *   K2 菜单加/减、确认，站点等待时手动放行；
 *   K3/K4 排针被 HC-SR04 占用，不接按键；板上第 5 个轻触键为硬件复位。
 *
 * 运行流程：
 *   上电先选内/外圈，再选停车时间；确认后按 K1 启动。
 *   站点停车时间 5 s 一档，0 = 按 K2 手动放行，默认 40 s，上限 120 s。
 *   停稳后 P2.2 输出高电平（CAR READY），机械臂光电看到车即抓；
 *   放行后按 ALT_ROUTE_EN 切换到另一圈（内→外→内……）。
 *
 * 避障：
 *   每 60 ms 测一次正前方距离（量程限制 60 cm，超时按前方无近障碍处理）；
 *   <=15 cm 连续 2 次停车，>=20 cm 连续 3 次恢复；15~20 cm 为回差区。
 *
 * OLED 调参：
 *   上电默认 STOP，按 K1 启动；长按 K1 约 0.8 s 进入参数菜单。
 *   菜单里 K1 短按 = 下一项，K2 短按 = +1 档，长按 K2 = -1 档，
 *   长按 K1 = 保存到 EEPROM 并退出（退出后仍为 STOP，需再按 K1 启动）。
 *   可调项：LEVEL / MOTOR / STEER / SPEED / KP / KI / KD / STOP / RESUME / CENTER。
 *   转向为 PID：steer = CENTER + STEER_SIGN*(e*KP + ∫e*KI + de*KD)；
 *   丢线时沿最后方向低速找线 600 ms，仍找不到才停。
 *
 * 说明：本文件只保留当前最终版，不再记录历史版本。
 *------------------------------------------------------------------------------------------------------------------*/

/* ---------------- 引脚 ---------------- */
#define PWMA            PWM3P_P24
#define PWMB            PWM4P_P26
#define AIN1            P25
#define AIN2            P23
#define BIN1            P27
#define BIN2            P45
#define SERVO           PWM6_P21

#define G1              P44
#define G2              P42
#define G3              P41
#define G4              P37
#define G5              P36

#define TRIG            P16
#define ECHO            P13
#define LED             P35
#define K1              P10
#define K2              P11

/* ---------------- 可调参数（默认值） ----------------
 * 这些默认值只在 EEPROM 没有有效参数时使用；运行中按菜单修改的是下面的 cfg_xxx 变量。
 */
#define DEF_LEVEL           0           /* 压黑线时传感器输出电平：0 或 1 */
#define DEF_MOTOR_SIGN      (-1)        /* 实车实测：默认 1 时两轮都倒转，改成 -1 */
#define DEF_STEER_SIGN      (+1)        /* 实车实测：线在 G5 侧应向右打角；若反向改成 -1 */
#define DEF_SPEED_BASE      3600        /* 直道基础占空比 1600..5000（外圈实测稳定） */
#define DEF_KP              240         /* 偏差 1 格 -> 240us */
#define DEF_KI              0           /* 外圈先不用积分，内圈用 5 */
#define DEF_KD              60          /* 偏差变化 -> 60us，提供阻尼 */
#define DEF_STOP_CM         15          /* 小于等于此距离停车 */
#define DEF_RESUME_CM       20          /* 大于等于此距离恢复（必须大于 STOP） */
#define DEF_CENTER_US       1500        /* 舵机中位，1300..1700us */
#define DEF_TRACK           1           /* 1=外圈 OUTER（上电默认） 0=内圈 INNER */

#define MOTOR_PWM_HZ        5000        /* 电机 PWM 频率，组 A */
#define SERVO_MIN_US        1000        /* 右极限 */
#define SERVO_MAX_US        2000        /* 左极限 */
#define SPEED_MIN           1600        /* 循迹最低占空比 */
#define LOST_STOP_MS        600         /* 丢线后先低速找线，600ms 仍找不到才停车 */
#define LOST_SPEED          1200        /* 丢线找线速度，低于正常循迹 */
#define LOST_STEER_US       450         /* 丢线时沿最后方向多打的角度 */
#define INT_LIMIT           20          /* 积分累计限幅，防止弯道积分饱和 */
#define BRANCH_WINDOW_MS    8000        /* 起步 8s 内允许"兜底解锁"（起跑到切点 <1m） */
#define BRANCH_ARM_MS       700         /* 没压到起跑黑条时的兜底解锁时间 */
#define BRANCH_BIAS_US      300         /* 切点处打角量，进内圈用 */
#define BRANCH_BIAS_MS      650         /* 打角持续时间：短了会滑回共用段，走成外圈 */
#define BRANCH_FOLLOW_PCT   50          /* 打角期间循迹权重降到 50%，别把车又拉回共用段 */
#define BRANCH_WIDE_MS      25          /* 线变宽持续这么久才认切点，滤掉单帧毛刺 */
#define BRANCH_MIN_SENSORS  2           /* 同时黑几路算"变宽"：实测正常直道只有 1 路灭，
                                          * 切点两条线进来才 2 路灭，所以门槛就是 2 */
#define BRANCH_INNER_LEFT   (+1)        /* 内圈分支在左：+1=向左切，场地反过来就改 -1 */

/* ---------------- 循迹算法参数（编译期，不进菜单） ----------------
 * 参考做法：
 *   1) 加权误差 + PID（五路数字探头的通用方案）
 *   2) 误差低通：五路探头是离散的，偏差会 0/1/2 跳档，D 项因此被放大成抖动
 *   3) 急弯开环补偿：PID 在急弯本就压不住，需在闭环之外补一把并降速
 *   4) 条件积分：偏差大时不累加，避免弯道积分饱和后回正过冲
 * 论文与官方实现：arXiv 2111.04149 / github.com/sametoguten/STM32-Line-Follower-with-PID
 */
#define ERR_FILT_SHIFT      2           /* 误差低通：每周期跟 1/4，约 4 个周期(20ms)收敛 */
#define KP_EDGE_PCT         100         /* |e|=1 时 KP 百分比，保持你调好的手感 */
#define KP_CURVE_PCT        135         /* |e|=2 急弯时 KP 放大到 135% */
#define CURVE_BOOST_US      150         /* 急弯在 PID 之外额外补的开环打角 */
#define SPD_STRAIGHT_PCT    100         /* |e|=0 直道：全速 */
#define SPD_EDGE_PCT        88          /* |e|=1：88% */
#define SPD_CURVE_PCT       62          /* |e|=2 急弯：先降到 62% 再拐 */
#define SPD_DE_PCT          8           /* 偏差每突变 1 格再降 8% */
#define SPD_BLIND_PCT       70          /* 五路全白（线在探头之间）时按 70% 速度直行 */

#define AVOID_STOP_CNT      2           /* 连续 2 次确认障碍 */
#define AVOID_CLEAR_CNT     3           /* 连续 3 次确认畅通 */
#define AVOID_PERIOD_MS     60          /* 测距周期，HC-SR04 建议 >=60ms */
#define AVOID_MAX_CM        60          /* 只关心 60cm 内，缩短阻塞时间 */

/* ---------------- 站点标记（指导书：启停车点 / 装卸货点） ----------------
 * 站点标记是横跨轨道的短黑条，多路会同时读到黑；正常循迹只有 1 路黑，
 * 内外圈切点 2 路黑，弯道里车身斜切偶尔会瞬间扫到 3 路。
 * 所以门槛必须取 4 路——3 路会在拐角误停（实测）。
 * 靠"全黑持续时长"滤掉毛刺和真正丢线：
 *   < STATION_MIN_MS       毛刺/过线抖动/拐角斜切，忽略
 *   STATION_MIN_MS..MAX_MS 站点标记 -> 停车
 *   > STATION_MAX_MS       车真的趴在黑里（丢线/手挡），不算站点
 * 另外要求进站前在直道稳定一段时间，避免弯道合并处误停。 */
#define STATION_MIN_MS      15          /* 全黑持续 >=15ms 才认作标记（拐角斜切更短） */
#define STATION_MAX_MS      250         /* 上限放得很宽：慢速过条也要能认 */
#define STATION_MIN_SENSORS 4           /* 同时黑的路数 >=4 才算横穿标记（拐角可能到 3） */
#define STATION_GAP_MS      1200        /* 两次停车最小间隔，防同一条线重复触发 */
#define STATION_STRAIGHT_MS 120         /* 进站前需在直道稳定 120ms */
#define STATION_OUT_MS      1500        /* 到位信号至少保持 1.5s，保证机械臂读到 */

#define DEF_DWELL_S         40          /* 站点停车等待秒数，默认 40 秒
                                         * （本次调试用 5 秒档，视频实测约 10 秒；
                                         *   0 = 按 K2 手动放行） */
#define DWELL_MAX_S         120         /* 停车时间上限，须 >= 机械臂一轮时长 */
#define DWELL_STEP_S        5           /* 上电选择界面 K1 每次 +5 秒 */
#define DEF_STATION_EN      1           /* 1 = 启用站点停车，0 = 只循迹不停 */
#define ALT_ROUTE_EN        1           /* 1=每次停站放行后内外圈交替；
                                         * 0=老行为，每圈都跑选定那一圈 */

/* 到位信号输出脚。注意：PDIP40 封装**没有 P1.2**（原理图 P1 只引出
 * P1.0/P1.1/P1.3/P1.4/P1.5/P1.6/P1.7），所以不能用 P1.2。
 * 默认 P2.2（网络名 PWM2，H5 舵机口第 2 脚，旁边第 3 脚就是 GND，最好接线）；
 * 若机械臂占了 H5，把下面三行一起换掉：
 *   改用 P2.0（PWM1 / H4）      -> P20, P2M0, P2M1, 0x01
 *   改用 P1.7（PWM5 / H6）      -> P17, P1M0, P1M1, 0x80
 *   改用 P0.0（LCD1602 排针第 7 脚，未插 LCD 时可用） -> P00, P0M0, P0M1, 0x01 */
#define STATION_OUT         P22
#define STATION_OUT_M0      P2M0
#define STATION_OUT_M1      P2M1
#define STATION_OUT_MASK    0x04

/* ---------------- 运行参数（菜单可改，EEPROM 可存） ---------------- */
static uint8  cfg_level      = DEF_LEVEL;
static int8   cfg_motor_sign = DEF_MOTOR_SIGN;
static int8   cfg_steer_sign = DEF_STEER_SIGN;
static uint16 cfg_speed_base = DEF_SPEED_BASE;
static uint16 cfg_kp         = DEF_KP;
static uint16 cfg_ki         = DEF_KI;
static uint16 cfg_kd         = DEF_KD;
static uint8  cfg_stop_cm    = DEF_STOP_CM;
static uint8  cfg_resume_cm  = DEF_RESUME_CM;
static uint16 cfg_center_us  = DEF_CENTER_US;
static uint8  cfg_track      = DEF_TRACK;
static uint8  cfg_dwell_s    = DEF_DWELL_S;      /* 站点等待秒数，0 = 手动 */
static uint8  cfg_station_en = DEF_STATION_EN;   /* 站点停车总开关 */
static uint8  cur_track      = DEF_TRACK;        /* 本圈实际跑的轨道
                                                  * （交替时变，不写 EEPROM） */

/* 内圈/外圈两套起始参数：切换轨道时加载，之后可在菜单里继续微调 */
typedef struct
{
    uint16 speed;
    uint16 kp;
    uint16 ki;
    uint16 kd;
} track_profile_t;

#define TRACK_COUNT         2
static const track_profile_t track_profiles[TRACK_COUNT] =
{
    { 2400, 280, 5, 80 },           /* 0 INNER：内圈慢、打角大、阻尼大 */
    { 3600, 240, 0, 60 }            /* 1 OUTER：外圈快，你实测稳定的那组 */
};

/* ---------------- 菜单 ---------------- */
#define MENU_CNT            12
#define KEY_LONG_MS         800         /* 长按判定时间 */
#define CFG_EEPROM_ADDR     0x0000      /* EEPROM 第 0 页，19 字节参数 */
#define CFG_MAGIC           0x5D        /* 参数区 magic；旧参数自动作废 */
#define CFG_LEN             19

static uint8 menu_mode = 0;
static uint8 menu_idx  = 0;

/* ---------------- 全局状态 ---------------- */
static uint8  g_blocked = 0;            /* 1 = 前方有障碍，停车等待 */
static uint16 g_distance = 999;         /* 最近一次距离，999 = 超时/无效 */
static uint8  g_sensor_err = 0;         /* 连续无效次数 */

/* 内/外圈切点短打角（每一圈都在同一个分岔点重来一次） */
static uint16 g_branch_window_ms = 0;
static uint16 g_branch_bias_ms = 0;
static uint16 g_branch_wide_ms = 0;
static int16  g_branch_bias = 0;
static uint8  g_branch_seen_bar = 0;    /* 1 = 见过起跑黑条，正在等它重新出现 */
static uint8  g_branch_clear_cnt = 0;   /* 黑条之后连续窄线次数 */
static uint8  g_branch_armed = 0;       /* 1 = 已跨过起跑条，可以找切点 */

/* ---------------- 站点状态（指导书流水线） ---------------- */
static uint8  g_mask_last = 0;          /* 上一控制周期的五路掩码，站点检测复用 */
static int8   g_err_last = 0;           /* 上一控制周期的误差，判断是否在直道 */
static uint16 g_station_gap = 0;        /* 距上次停站的毫秒数 */
static uint8  g_station_active = 0;     /* 1 = 正在过标记线，此时全黑不按丢线处理 */
static uint8  g_station_hit = 0;        /* 1 = 检测到站点，交主循环停车 */
static uint8  g_station_cnt = 0;        /* 已停靠站数，OLED 显示，用于答辩演示 */

/* ---------------- 函数声明 ---------------- */
void motor_init(void);
void motor_set(int16 speed);
void servo_init(void);
void servo_set(uint16 pulse_us);
void track_init(void);
uint8 track_mask(void);
uint8 track_mask_filtered(void);
int8 track_error(void);
void track_control(void);
void track_apply(uint8 idx);
void track_start_reset(void);
void route_next_lap(void);
void track_select(void);
void hcsr04_init(void);
uint8 hcsr04_read(uint16 *cm, uint16 max_cm);
void avoid_poll(void);
uint8 avoid_blocked(void);
uint16 avoid_distance(void);
void station_poll(void);
void station_reset(void);
void oled_show_dwell(uint16 left_s);
uint8 key_events(void);
void oled_show(uint8 run);

void cfg_load(void);
uint8 cfg_save(void);
void menu_enter(void);
void menu_show_static(void);
void menu_draw_value(void);
void menu_draw_live(void);
void menu_step(int8 dir);
int16 menu_get(void);
void menu_set(int16 v);
uint8 *menu_name(uint8 idx);
void oled_clear_line(uint8 y);

/* ================================================================
 * 电机
 * ================================================================ */
void motor_init(void)
{
    /* 方向脚 + PWM 脚都设推挽 */
    P2M0 |= 0xF8;                   /* P2.3 / P2.4 / P2.5 / P2.6 / P2.7 */
    P2M1 &= ~0xF8;
    P4M0 |= 0x20;                   /* P4.5 */
    P4M1 &= ~0x20;

    AIN1 = 1; AIN2 = 1;             /* 上电先刹车，防止乱转 */
    BIN1 = 1; BIN2 = 1;

    pwm_init(PWMA, MOTOR_PWM_HZ, 0);
    pwm_init(PWMB, MOTOR_PWM_HZ, 0);
}

/* speed > 0 前进，speed < 0 后退，0 刹车；范围 -10000..10000 */
void motor_set(int16 speed)
{
    uint16 duty;
    uint8  dir;

    speed = (int16)(speed * cfg_motor_sign);

    if(speed > 0)
    {
        dir = 1;
        duty = (uint16)speed;
    }
    else if(speed < 0)
    {
        dir = 2;
        duty = (uint16)(-speed);
    }
    else
    {
        dir = 0;
        duty = 0;
    }

    if(duty > PWM_DUTY_MAX)
    {
        duty = PWM_DUTY_MAX;
    }

    if(dir == 1)                    /* 前进：AIN 0/1，BIN 0/1 */
    {
        AIN1 = 0; AIN2 = 1;
        BIN1 = 0; BIN2 = 1;
    }
    else if(dir == 2)               /* 后退：AIN 1/0，BIN 1/0 */
    {
        AIN1 = 1; AIN2 = 0;
        BIN1 = 1; BIN2 = 0;
    }
    else                            /* 刹车：1/1，输出短接 */
    {
        AIN1 = 1; AIN2 = 1;
        BIN1 = 1; BIN2 = 1;
    }

    pwm_duty(PWMA, duty);
    pwm_duty(PWMB, duty);
}

/* ================================================================
 * 舵机
 * ================================================================ */
void servo_init(void)
{
    P2M0 |= 0x02;                   /* P2.1 推挽 */
    P2M1 &= ~0x02;
    pwm_init(SERVO, 50, cfg_center_us / 2);   /* 50Hz，1 count = 2us */
}

void servo_set(uint16 pulse_us)
{
    if(pulse_us < SERVO_MIN_US) pulse_us = SERVO_MIN_US;
    if(pulse_us > SERVO_MAX_US) pulse_us = SERVO_MAX_US;
    pwm_duty(SERVO, pulse_us / 2);
}

/* ================================================================
 * 五路循迹
 * ================================================================ */
void track_init(void)
{
    /* G1..G5 全部准双向输入 */
    P4M0 &= ~0x16;                  /* P4.1 / P4.2 / P4.4 */
    P4M1 &= ~0x16;
    P3M0 &= ~0xC0;                  /* P3.6 / P3.7 */
    P3M1 &= ~0xC0;
}

/* bit0..bit4 = G1..G5，1 表示压黑线 */
uint8 track_mask(void)
{
    uint8 raw;
    uint8 m;

    raw  = (uint8)(G1 ? 0x01 : 0x00);
    raw |= (uint8)(G2 ? 0x02 : 0x00);
    raw |= (uint8)(G3 ? 0x04 : 0x00);
    raw |= (uint8)(G4 ? 0x08 : 0x00);
    raw |= (uint8)(G5 ? 0x10 : 0x00);

    if(cfg_level)
    {
        m = raw & 0x1F;
    }
    else
    {
        m = (uint8)(~raw) & 0x1F;
    }
    return m;
}

/* 3 次采样多数表决：滤掉单次阴影/反光造成的跳变，10ms 内跟上线变化 */
uint8 track_mask_filtered(void)
{
    static uint8 h0 = 0, h1 = 0, h2 = 0;
    static uint8 started = 0;
    uint8 raw;
    uint8 m = 0;
    uint8 i;
    uint8 b;

    raw = track_mask();
    if(!started)
    {
        h0 = raw;
        h1 = raw;
        h2 = raw;
        started = 1;
    }
    else
    {
        h2 = h1;
        h1 = h0;
        h0 = raw;
    }

    for(i = 0; i < 5; i++)
    {
        b = (uint8)(((h0 >> i) & 1) + ((h1 >> i) & 1) + ((h2 >> i) & 1));
        if(b >= 2)
        {
            m |= (uint8)(1 << i);
        }
    }
    return m;
}

/* 返回 -2..+2（负=线在 G1 侧，正=线在 G5 侧），99 = 丢线/全黑异常 */
int8 track_error(void)
{
    static uint16 all_black_ms = 0;
    uint8  m;
    uint8  i;
    uint8  cnt;
    int16  sum;

    m = track_mask_filtered();
    g_mask_last = m;
    if(m == 0)
    {
        /* 五路全白：黑线正落在两个探头之间（这条线比探头间距还窄，很常见）。
         * 绝不停车。这里保留上一次的偏差方向（只留符号），让车继续沿原方向修，
         * 比直接归零更不容易漂出去。 */
        all_black_ms = 0;
        if(g_err_last == 99 || g_err_last == 0)
        {
            g_err_last = 0;
            return 0;
        }
        g_err_last = (g_err_last > 0) ? 1 : -1;
        return g_err_last;
    }

    /* 五路同时黑超过 100ms：正常窄黑线不会这样，按阴影/异常处理，进入找线。
     * 但过站点标记线时本来就会全黑，此时不能判丢线，否则车在站前就开始找线。 */
    if(m == 0x1F)
    {
        all_black_ms += 5;
        if(all_black_ms >= 100 && !g_station_active)
        {
            g_err_last = 99;
            return 99;
        }
    }
    else
    {
        all_black_ms = 0;
    }

    sum = 0;
    cnt = 0;
    for(i = 0; i < 5; i++)
    {
        if(m & (uint8)(1 << i))
        {
            sum += (int16)i - 2;     /* -2 -1 0 +1 +2 */
            cnt++;
        }
    }
    return (int8)(sum / (int16)cnt);
}

/* ================================================================
 * 站点检测：指导书要求“AGV 运行至停车上货点停车 / 至停车点停车”
 * 每 5ms 调用一次，必须在 track_control() 之前，读上一周期的采样结果
 * ================================================================ */
void station_poll(void)
{
    static uint16 hold_ms = 0;          /* 本段全黑已持续多久 */
    static uint16 straight_ms = 0;      /* 进站前已在直道稳定多久 */
    uint8  i;
    uint8  black_cnt;

    black_cnt = 0;
    for(i = 0; i < 5; i++)
    {
        if(g_mask_last & (uint8)(1 << i)) black_cnt++;
    }

    if(g_station_gap < STATION_GAP_MS)
    {
        g_station_gap += 5;
    }

    if(!cfg_station_en)
    {
        hold_ms = 0;
        g_station_active = 0;
        return;
    }

    /* 直道计时：偏差 0/1 格算直道，2 格或丢线清零 */
    if(g_err_last >= -1 && g_err_last <= 1)
    {
        if(straight_ms < 60000) straight_ms += 5;
    }
    else
    {
        straight_ms = 0;
    }

    if(black_cnt >= STATION_MIN_SENSORS)
    {
        hold_ms += 5;
        if(hold_ms >= STATION_MIN_MS)
        {
            g_station_active = 1;       /* 确认是标记线，全黑不再判丢线 */
        }
        return;
    }

    /* 全黑结束，结算这一段：长度落在窗口内、且在直道、且间隔够久才停车 */
    if(hold_ms >= STATION_MIN_MS && hold_ms <= STATION_MAX_MS
       && straight_ms >= STATION_STRAIGHT_MS
       && g_station_gap >= STATION_GAP_MS)
    {
        g_station_hit = 1;
        g_station_gap = 0;
        g_station_cnt++;
        if(g_station_cnt > 99) g_station_cnt = 99;
    }
    hold_ms = 0;
    g_station_active = 0;
}

/* 清站点检测状态，启动/换圈时调用 */
void station_reset(void)
{
    g_station_hit = 0;
    g_station_active = 0;
    g_station_gap = 0;
}

/* 每次按 K1 启动时复位：切点判定按"圈"循环，每圈都能重新打角 */
void track_start_reset(void)
{
    g_branch_window_ms = BRANCH_WINDOW_MS;
    g_branch_bias_ms = 0;
    g_branch_wide_ms = 0;
    g_branch_bias = 0;
    g_branch_seen_bar = 0;
    g_branch_clear_cnt = 0;
    g_branch_armed = 0;
    station_reset();                /* 起步 1.2s 内不认站点，避开起跑黑条 */
}

/* 停站放行后切到另一圈（内外交替）
 * 车刚离开停站黑条，这里直接把切点判定重新武装：
 * 接下来第一次"2 路以上变宽"就是分岔点，按新圈决定打不打角。
 * 同时加载新圈的速度/PID 参数（内圈慢、打角大；外圈快）。 */
void route_next_lap(void)
{
#if ALT_ROUTE_EN
    cur_track = (uint8)(cur_track ^ 1);         /* 0<->1 交替 */
    if(cur_track >= TRACK_COUNT) cur_track = 0;
    track_apply(cur_track);

    /* 不立刻 armed：放行瞬间车可能还压在停车黑条上，若马上 armed
     * 会把"还压在黑条上"误判成切点变宽，车一出站就歪。
     * 这里只当"刚见过黑条"，等连续 3 帧窄线（约 15ms）后由主循环
     * 正常置 armed，下一处真正的变宽才是分岔。 */
    g_branch_armed    = 0;
    g_branch_seen_bar = 1;
    g_branch_clear_cnt = 0;
    g_branch_wide_ms  = 0;
    g_branch_bias_ms  = 0;
    g_branch_bias     = 0;
    g_branch_window_ms = 0;                     /* 关掉起步兜底，避免误打角 */
#else
    track_start_reset();                        /* 关闭交替：保持原圈跑 */
#endif
}

/* 巡线控制：读偏差、低通和 PID 运算、输出转向和速度 */
void track_control(void)
{
    static int8  last_err = 0;
    static int16 integ = 0;
    static uint16 lost_ms = 0;
    static int16 e_fp = 0;          /* 低通后的误差，Q4 定点（实际值 ×16） */
    static int16 e_fp_last = 0;

    int8  e;
    int16 steer;
    int16 sp;
    int16 ad;
    int16 de;
    int16 d_abs;
    int16 dfp;
    int16 pterm;
    int16 dterm;
    uint8 mraw;
    uint8 cnt;
    uint8 i;

    e = track_error();
    g_err_last = e;
    if(g_branch_window_ms >= 5)
    {
        g_branch_window_ms -= 5;
    }

    if(e == 99)                     /* 丢线：先沿最后方向低速找线，超时才停车 */
    {
        lost_ms += 5;
        integ = 0;                  /* 丢线时清积分，避免重新找到线时积分饱和 */
        e_fp = 0;                   /* 同时清低通状态，重新入线时从柔和开始 */
        e_fp_last = 0;
        if(last_err > 0)
        {
            servo_set((uint16)(cfg_center_us + cfg_steer_sign * LOST_STEER_US));
        }
        else if(last_err < 0)
        {
            servo_set((uint16)(cfg_center_us - cfg_steer_sign * LOST_STEER_US));
        }
        else
        {
            servo_set(cfg_center_us);
        }

        if(lost_ms >= LOST_STOP_MS)
        {
            motor_set(0);
        }
        else
        {
            motor_set(LOST_SPEED);
        }
        return;
    }

    lost_ms = 0;
    de = (int16)(e - last_err);

    /* ---------- 内外圈切点选择：按"圈"循环，不是只做一次 ----------
     * 车是逆时针跑的，每圈经过的固定顺序是：
     *     起跑竖线(5 路全黑) -> 约 1 米直道 -> 切点(2 路黑) -> 内圈各弯角 -> 回到竖线
     * 所以判据取"每圈的起跑黑条"做复位：越过黑条之后第一次出现变宽就是切点。
     * 内圈的其余拐角虽然也是 2 路黑，但都排在切点之后，此时判定已经被用掉，
     * 不会再误触发。外圈不打角，整段跳过。
     * 原来用 g_branch_done 永久锁存，只切第一圈，第二圈起就滑回共用段走外圈了。 */
    if(cur_track == 0)              /* 按"本圈实际轨道"决定切不切内圈 */
    {
        mraw = track_mask();
        cnt = 0;
        for(i = 0; i < 5; i++)
        {
            if(mraw & (uint8)(1 << i)) cnt++;
        }

        if(!g_branch_armed)
        {
            /* 等待起跑黑条：压到 5 路全黑后，再回到窄线连续 3 帧即重新待命 */
            if(cnt >= 5)
            {
                g_branch_seen_bar = 1;
                g_branch_clear_cnt = 0;
            }
            else if(g_branch_seen_bar && cnt < BRANCH_MIN_SENSORS)
            {
                if(g_branch_clear_cnt < 3) g_branch_clear_cnt++;
            }
            else
            {
                g_branch_clear_cnt = 0;
            }

            if(g_branch_seen_bar && g_branch_clear_cnt >= 3)
            {
                g_branch_armed = 1;
                g_branch_wide_ms = 0;
            }
            /* 起步时车没压在黑条上：前 8s 内 700ms 后兜底解锁，保证第一圈也能切 */
            else if(g_branch_window_ms
                    && g_branch_window_ms <= (BRANCH_WINDOW_MS - BRANCH_ARM_MS))
            {
                g_branch_armed = 1;
                g_branch_wide_ms = 0;
            }
        }
        else if(cnt >= BRANCH_MIN_SENSORS)    /* 待命后才找"变宽" */
        {
            g_branch_wide_ms += 5;
            if(g_branch_wide_ms >= BRANCH_WIDE_MS)   /* 持续 25ms，排除单帧毛刺 */
            {
                g_branch_bias = (int16)cfg_steer_sign
                              * (int16)(-(int16)BRANCH_INNER_LEFT)
                              * BRANCH_BIAS_US;
                g_branch_bias_ms = BRANCH_BIAS_MS;

                /* 本圈用掉了：退回"等下一次起跑黑条"，一圈后自动重新待命 */
                g_branch_armed = 0;
                g_branch_seen_bar = 0;
                g_branch_clear_cnt = 0;
                g_branch_wide_ms = 0;
            }
        }
        else
        {
            g_branch_wide_ms = 0;
        }
    }

    /* ---------- 1. 误差低通：把五路的离散跳档磨成连续量 ----------
     * 五路探头间距固定，偏差只能在 -2/-1/0/+1/+2 之间跳。
     * 直接把跳变喂给 D 项，舵机会一顿一顿；低通后 P、D 都连续。 */
    dfp = (((int16)e) << 4) - e_fp;
    e_fp += dfp / 4;                /* 每周期跟 1/4，约 20ms 收敛 */

    ad = (e > 0) ? (int16)e : (int16)(-e);
    d_abs = (de > 0) ? de : (int16)(-de);
    if(d_abs > 2) d_abs = 2;

    /* ---------- 2. 增益调度：小偏差柔、大偏差狠 ---------- */
    pterm = (int16)((e_fp * (int16)cfg_kp) / 16);
    if(ad >= 2)
    {
        pterm = (int16)(((int32)pterm * KP_CURVE_PCT) / 100);
    }
    else if(ad == 1)
    {
        pterm = (int16)(((int32)pterm * KP_EDGE_PCT) / 100);
    }
    /* ad==0 时不额外缩放，让 e_fp 的残余量自然衰减，避免回正一顿 */

    /* ---------- 3. 条件积分：偏差大时停止累加 ----------
     * 弯道里一直累加会把积分顶饱和，出弯就冲出去；只在 |e|<=1 时积分。 */
    if(ad <= 1)
    {
        integ += (int16)e;
        if(integ > INT_LIMIT) integ = INT_LIMIT;
        if(integ < -INT_LIMIT) integ = -INT_LIMIT;
    }
    else
    {
        integ = 0;
    }

    /* ---------- 4. D 项：用低通后误差的差分，天然平滑 ---------- */
    dterm = (int16)(((e_fp - e_fp_last) * (int16)cfg_kd) / 16);
    e_fp_last = e_fp;

    steer = (int16)cfg_center_us
          + (int16)cfg_steer_sign * (pterm + integ * (int16)cfg_ki + dterm);

    /* ---------- 5. 急弯开环补偿 ----------
     * PID 在急弯本来就压不住（论文结论）：偏差打到最外一路时，
     * 在闭环之外再补一个固定打角，同时把速度压到 62%。 */
    if(ad >= 2)
    {
        steer += (int16)cfg_steer_sign
               * ((e > 0) ? (int16)CURVE_BOOST_US : (int16)(-CURVE_BOOST_US));
    }

    if(g_branch_bias_ms >= 5)
    {
        /* 打角期间把循迹权重压到 50%：
         * 若仍然 100% 跟随，探头一看到内圈线就会把车往右拉回共用段，
         * 结果就是车头点一下又直走，绕成外圈。 */
        steer = (int16)cfg_center_us
              + (int16)(((int32)(steer - (int16)cfg_center_us) * BRANCH_FOLLOW_PCT) / 100)
              + g_branch_bias;
        g_branch_bias_ms -= 5;
    }
    if(steer < SERVO_MIN_US) steer = SERVO_MIN_US;
    if(steer > SERVO_MAX_US) steer = SERVO_MAX_US;
    servo_set((uint16)steer);

    /* ---------- 6. 速度分档：直道全速，弯道先降速再拐 ---------- */
    if(ad == 0)
    {
        sp = (int16)cfg_speed_base;
    }
    else if(ad == 1)
    {
        sp = (int16)(((uint32)cfg_speed_base * SPD_EDGE_PCT) / 100);
        sp -= (int16)((uint32)d_abs * (((uint32)cfg_speed_base * SPD_DE_PCT) / 100));
    }
    else
    {
        sp = (int16)(((uint32)cfg_speed_base * SPD_CURVE_PCT) / 100);
    }
    /* 五路全白（线在两个探头之间）时降速盲走：不再停车，只是别冲太快 */
    if(g_mask_last == 0)
    {
        sp = (int16)(((uint32)sp * SPD_BLIND_PCT) / 100);
    }
    if(sp < SPEED_MIN) sp = SPEED_MIN;
    motor_set(sp);
    last_err = e;
}

/* 切换轨道时加载该轨道的起始参数；之后仍可用菜单微调 */
void track_apply(uint8 idx)
{
    if(idx >= TRACK_COUNT) idx = 0;
    cfg_speed_base = track_profiles[idx].speed;
    cfg_kp         = track_profiles[idx].kp;
    cfg_ki         = track_profiles[idx].ki;
    cfg_kd         = track_profiles[idx].kd;
}

/* ================================================================
 * HC-SR04：固定正前方，TIM1 轮询，无中断
 * ================================================================ */
void hcsr04_init(void)
{
    TRIG = 0;

    P1M0 |= 0x40;                   /* TRIG = P1.6 推挽 */
    P1M1 &= ~0x40;
    P1M0 &= ~0x08;                  /* ECHO = P1.3 输入 */
    P1M1 &= ~0x08;

    TMOD = (TMOD & 0x0F) | 0x10;    /* TIM1 方式 1，16 位 */
    AUXR |= 0x40;                   /* TIM1 1T */
    TR1 = 0;
    TF1 = 0;
}

/* 返回 0 = 测量有效；1 = 超时/无效。cm 只在有效时更新 */
uint8 hcsr04_read(uint16 *cm, uint16 max_cm)
{
    uint32 ov;
    uint32 t;
    uint32 limit;
    uint16 n;
    uint16 c;

    *cm = 0;

    /* 1. 10us 触发脉冲（用 TIM1 计数，不用 delay_us） */
    TRIG = 0;
    TH1 = 0; TL1 = 0; TF1 = 0;
    TR1 = 1;
    TRIG = 1;
    do
    {
        n = (uint16)(((uint16)TH1 << 8) | TL1);
    }while(n < 450);
    TRIG = 0;
    TR1 = 0;

    /* 2. 等 ECHO 上升沿，最多约 1.5ms */
    TH1 = 0; TL1 = 0; TF1 = 0;
    ov = 0;
    TR1 = 1;
    while(!ECHO)
    {
        if(TF1)
        {
            TF1 = 0;
            ov += 65536UL;
            if(ov > 70000UL)
            {
                TR1 = 0;
                return 1;
            }
        }
    }

    /* 3. 测高电平宽度，超过 max_cm 对应时间就返回（不无限等） */
    TH1 = 0; TL1 = 0; TF1 = 0;
    ov = 0;
    limit = (uint32)max_cm * 58UL * (sys_clk / 1000000UL);

    while(ECHO)
    {
        if(TF1)
        {
            TF1 = 0;
            ov += 65536UL;
            if(ov > limit)
            {
                TR1 = 0;
                return 1;
            }
        }
    }
    t = ov + (uint32)(((uint16)TH1 << 8) | TL1);
    TR1 = 0;

    if(t < 200UL)                   /* 小于约 4.5us，不是有效回波 */
    {
        return 1;
    }

    /* cm = ticks / (58us/cm * sys_clk_MHz)
     * 例如 44.2368MHz：1cm = 58 * 44.2368 ≈ 2566 个 1T tick
     */
    c = (uint16)(t / (58UL * (sys_clk / 1000000UL)));
    if(c > 500)
    {
        return 1;
    }

    *cm = c;
    return 0;
}

/* 每 60ms 调用一次 */
void avoid_poll(void)
{
    static uint8 stop_cnt = 0;
    static uint8 clear_cnt = 0;

    uint16 cm;

    if(hcsr04_read(&cm, AVOID_MAX_CM) == 0)
    {
        g_sensor_err = 0;
        g_distance = cm;

        if(cm <= cfg_stop_cm)
        {
            clear_cnt = 0;
            if(stop_cnt < 250) stop_cnt++;
            if(stop_cnt >= AVOID_STOP_CNT)
            {
                g_blocked = 1;
            }
        }
        else if(cm >= cfg_resume_cm)
        {
            stop_cnt = 0;
            if(clear_cnt < 250) clear_cnt++;
            if(clear_cnt >= AVOID_CLEAR_CNT)
            {
                g_blocked = 0;
            }
        }
        else
        {
            /* 15..20cm 回差区：保持当前状态，避免走走停停 */
        }
    }
    else
    {
        /* 60cm 内没有回波：按“前方无近障碍”处理；连续无效只做提示，不锁死 */
        g_distance = 999;
        if(g_sensor_err < 250) g_sensor_err++;
        if(g_sensor_err >= 3)
        {
            g_blocked = 0;
            stop_cnt = 0;
            clear_cnt = 0;
        }
    }
}

/* 返回 1 表示前方有障碍，主循环据此停车 */
uint8 avoid_blocked(void)
{
    return g_blocked;
}

/* 返回最近一次有效距离，999 表示超时/无效 */
uint16 avoid_distance(void)
{
    return g_distance;
}

/* ================================================================
 * 按键事件：每 5ms 调一次
 *   短按：按下后松开，且未达到长按时间
 *   长按：按住达到 KEY_LONG_MS，只报一次；松开不再报短按
 * 返回 bit0=K1短按 bit1=K1长按 bit2=K2短按 bit3=K2长按
 * ================================================================ */
#define KEY_K1_SHORT    0x01
#define KEY_K1_LONG     0x02
#define KEY_K2_SHORT    0x04
#define KEY_K2_LONG     0x08

uint8 key_events(void)
{
    static uint8  c1 = 0, c2 = 0;       /* 消抖计数 */
    static uint8  s1 = 0, s2 = 0;       /* 稳定按下状态 */
    static uint16 h1 = 0, h2 = 0;       /* 按住时长 */
    static uint8  l1 = 0, l2 = 0;       /* 长按已上报 */

    uint8 ev = 0;
    uint8 now;

    /* ---- K1 ---- */
    if(K1 == 0) { if(c1 < 3) c1++; } else { if(c1 > 0) c1--; }
    now = (c1 >= 2) ? 1 : 0;
    if(now && !s1)
    {
        s1 = 1; h1 = 0; l1 = 0;
    }
    else if(!now && s1)
    {
        s1 = 0;
        if(!l1) ev |= KEY_K1_SHORT;
    }
    if(s1)
    {
        if(h1 < 1000) h1 += 5;
        if(!l1 && h1 >= KEY_LONG_MS)
        {
            l1 = 1;
            ev |= KEY_K1_LONG;
        }
    }

    /* ---- K2 ---- */
    if(K2 == 0) { if(c2 < 3) c2++; } else { if(c2 > 0) c2--; }
    now = (c2 >= 2) ? 1 : 0;
    if(now && !s2)
    {
        s2 = 1; h2 = 0; l2 = 0;
    }
    else if(!now && s2)
    {
        s2 = 0;
        if(!l2) ev |= KEY_K2_SHORT;
    }
    if(s2)
    {
        if(h2 < 1000) h2 += 5;
        if(!l2 && h2 >= KEY_LONG_MS)
        {
            l2 = 1;
            ev |= KEY_K2_LONG;
        }
    }

    return ev;
}

/* ================================================================
 * 参数存取：EEPROM 第 0 页，19 字节
 *   [0] 0x5D  [1] LEVEL  [2] MOTOR  [3] STEER
 *   [4..5] SPEED  [6..7] KP  [8..9] KD
 *   [10] STOP  [11] RESUME  [12..13] CENTER
 *   [14] KI  [15] ROUTE  [16] DWELL  [17] STATION  [18] 校验和
 * ================================================================ */
static uint8 cfg_checksum(uint8 *b)
{
    uint8 i;
    uint8 sum = 0;

    for(i = 1; i < (CFG_LEN - 1); i++)
    {
        sum += b[i];
    }
    return sum;
}

static void cfg_defaults(void)
{
    cfg_level      = DEF_LEVEL;
    cfg_motor_sign = DEF_MOTOR_SIGN;
    cfg_steer_sign = DEF_STEER_SIGN;
    cfg_speed_base = DEF_SPEED_BASE;
    cfg_kp         = DEF_KP;
    cfg_ki         = DEF_KI;
    cfg_kd         = DEF_KD;
    cfg_stop_cm    = DEF_STOP_CM;
    cfg_resume_cm  = DEF_RESUME_CM;
    cfg_center_us  = DEF_CENTER_US;
    cfg_track      = DEF_TRACK;
    cfg_dwell_s    = DEF_DWELL_S;
    cfg_station_en = DEF_STATION_EN;
    track_apply(DEF_TRACK);         /* 默认参数与默认轨道保持一致 */
}

static uint8 cfg_valid(uint8 *b)
{
    uint16 v;

    if(b[0] != CFG_MAGIC) return 0;
    if(b[14] > 50) return 0;
    if(b[15] >= TRACK_COUNT) return 0;
    if(b[16] > DWELL_MAX_S) return 0;       /* DWELL 0..120s */
    if(b[17] > 1) return 0;                 /* STATION 0/1 */
    if(b[18] != cfg_checksum(b)) return 0;
    if(b[1] > 1 || b[2] > 1 || b[3] > 1) return 0;

    v = ((uint16)b[5] << 8) | b[4];
    if(v < SPEED_MIN || v > 5000) return 0;

    v = ((uint16)b[7] << 8) | b[6];
    if(v > 300) return 0;

    v = ((uint16)b[9] << 8) | b[8];
    if(v > 200) return 0;

    if(b[10] < 5 || b[10] > 40) return 0;
    if(b[11] <= b[10] || b[11] > 60) return 0;

    v = ((uint16)b[13] << 8) | b[12];
    if(v < 1300 || v > 1700) return 0;

    return 1;
}

static void cfg_apply(uint8 *b)
{
    cfg_level      = (b[1] != 0) ? 1 : 0;
    cfg_motor_sign = (b[2] != 0) ? -1 : 1;
    cfg_steer_sign = (b[3] != 0) ? -1 : 1;
    cfg_speed_base = ((uint16)b[5] << 8) | b[4];
    cfg_kp         = ((uint16)b[7] << 8) | b[6];
    cfg_ki         = b[14];
    cfg_kd         = ((uint16)b[9] << 8) | b[8];
    cfg_stop_cm    = b[10];
    cfg_resume_cm  = b[11];
    cfg_center_us  = ((uint16)b[13] << 8) | b[12];
    cfg_track      = b[15];
    cfg_dwell_s    = b[16];
    cfg_station_en = (b[17] != 0) ? 1 : 0;
}

/* 从 EEPROM 读参数；校验失败则恢复默认值 */
void cfg_load(void)
{
    uint8 b[CFG_LEN];

    iap_init();
    iap_read_bytes(CFG_EEPROM_ADDR, b, CFG_LEN);
    iap_idle();

    if(cfg_valid(b))
    {
        cfg_apply(b);
    }
    else
    {
        cfg_defaults();
    }
}

/* 把当前参数写入 EEPROM，返回 1 表示成功 */
uint8 cfg_save(void)
{
    uint8 b[CFG_LEN];
    uint8 i;
    uint8 ok;
    uint8 ea;

    b[0] = CFG_MAGIC;
    b[1] = cfg_level;
    b[2] = (cfg_motor_sign > 0) ? 0 : 1;
    b[3] = (cfg_steer_sign > 0) ? 0 : 1;
    b[4] = (uint8)(cfg_speed_base & 0xFF);
    b[5] = (uint8)(cfg_speed_base >> 8);
    b[6] = (uint8)(cfg_kp & 0xFF);
    b[7] = (uint8)(cfg_kp >> 8);
    b[8] = (uint8)(cfg_kd & 0xFF);
    b[9] = (uint8)(cfg_kd >> 8);
    b[10] = cfg_stop_cm;
    b[11] = cfg_resume_cm;
    b[12] = (uint8)(cfg_center_us & 0xFF);
    b[13] = (uint8)(cfg_center_us >> 8);
    b[14] = (uint8)cfg_ki;
    b[15] = cfg_track;
    b[16] = cfg_dwell_s;
    b[17] = cfg_station_en;
    b[18] = 0;
    b[18] = cfg_checksum(b);

    ea = EA;
    EA = 0;                         /* 写 EEPROM 期间关中断，避免时序被打断 */
    iap_init();
    IAP_CONTR &= ~0x01;             /* 清上一次 IAP 错误标志 */
    iap_erase_page(CFG_EEPROM_ADDR);
    delay_ms(5);
    for(i = 0; i < CFG_LEN; i++)    /* 逐字节写，字节之间留 1ms，避免写不进去 */
    {
        iap_write_bytes((uint16)(CFG_EEPROM_ADDR + i), &b[i], 1);
        delay_ms(1);
    }
    delay_ms(5);
    ok = (iap_get_cmd_state() == 0) ? 1 : 0;
    iap_idle();
    EA = ea;

    return ok;
}

/* ================================================================
 * 菜单：12 项，K1 换项/长按保存退出，K2 加减
 * ================================================================ */
uint8 *menu_name(uint8 idx)
{
    switch(idx)
    {
        case 0: return (uint8 *)"LEVEL";
        case 1: return (uint8 *)"MOTOR";
        case 2: return (uint8 *)"STEER";
        case 3: return (uint8 *)"SPEED";
        case 4: return (uint8 *)"KP";
        case 5: return (uint8 *)"KI";
        case 6: return (uint8 *)"KD";
        case 7: return (uint8 *)"STOP";
        case 8: return (uint8 *)"RESUME";
        case 9: return (uint8 *)"CENTER";
        case 10: return (uint8 *)"DWELL";
        case 11: return (uint8 *)"STATION";
        default: return (uint8 *)"?";
    }
}

int16 menu_get(void)
{
    switch(menu_idx)
    {
        case 0: return (int16)cfg_level;
        case 1: return (int16)cfg_motor_sign;
        case 2: return (int16)cfg_steer_sign;
        case 3: return (int16)cfg_speed_base;
        case 4: return (int16)cfg_kp;
        case 5: return (int16)cfg_ki;
        case 6: return (int16)cfg_kd;
        case 7: return (int16)cfg_stop_cm;
        case 8: return (int16)cfg_resume_cm;
        case 9: return (int16)cfg_center_us;
        case 10: return (int16)cfg_dwell_s;
        case 11: return (int16)cfg_station_en;
        default: return 0;
    }
}

void menu_set(int16 v)
{
    switch(menu_idx)
    {
        case 0:
            cfg_level = (v != 0) ? 1 : 0;
            break;
        case 1:
            cfg_motor_sign = (v < 0) ? -1 : 1;
            break;
        case 2:
            cfg_steer_sign = (v < 0) ? -1 : 1;
            break;
        case 3:
            cfg_speed_base = (uint16)v;
            break;
        case 4:
            cfg_kp = (uint16)v;
            break;
        case 5:
            cfg_ki = (uint16)v;
            break;
        case 6:
            cfg_kd = (uint16)v;
            break;
        case 7:
            cfg_stop_cm = (uint8)v;
            if(cfg_resume_cm <= cfg_stop_cm)
            {
                cfg_resume_cm = (uint8)(cfg_stop_cm + 1);
            }
            break;
        case 8:
            cfg_resume_cm = (uint8)v;
            break;
        case 9:
            cfg_center_us = (uint16)v;
            break;
        case 10:
            cfg_dwell_s = (uint8)v;
            break;
        case 11:
            cfg_station_en = (v != 0) ? 1 : 0;
            break;
        default:
            break;
    }
}

void menu_step(int8 dir)
{
    int16 v;
    int16 lo;
    int16 hi;
    int16 st;

    v = menu_get();
    st = 1;

    switch(menu_idx)
    {
        case 0: lo = 0;    hi = 1;    st = 1;   break;   /* LEVEL 0/1 */
        case 1: lo = -1;   hi = 1;    st = 2;   break;   /* MOTOR -1/+1 */
        case 2: lo = -1;   hi = 1;    st = 2;   break;   /* STEER -1/+1 */
        case 3: lo = 1600; hi = 5000; st = 200; break;   /* SPEED */
        case 4: lo = 0;    hi = 300;  st = 10;  break;   /* KP */
        case 5: lo = 0;    hi = 50;   st = 5;   break;   /* KI */
        case 6: lo = 0;    hi = 200;  st = 10;  break;   /* KD */
        case 7: lo = 5;    hi = 40;   st = 1;   break;   /* STOP */
        case 8: lo = (int16)cfg_stop_cm + 1; hi = 60; st = 1; break; /* RESUME */
        case 9: lo = 1300; hi = 1700; st = 10;  break;   /* CENTER */
        case 10: lo = 0;   hi = DWELL_MAX_S; st = DWELL_STEP_S; break; /* DWELL，0=手动放行 */
        case 11: lo = 0;   hi = 1;    st = 1;   break;   /* STATION 开/关 */
        default: lo = 0; hi = 0; st = 1; break;
    }

    if(dir > 0)
    {
        v += st;
        if(v > hi) v = lo;
    }
    else
    {
        v -= st;
        if(v < lo) v = hi;
    }
    menu_set(v);
}

/* 用空格覆盖整行，避免旧字符残留 */
void oled_clear_line(uint8 y)
{
    uint8 i;

    for(i = 0; i < 21; i++)
    {
        OLED_ShowChar((uint8)(i * 6), y, ' ', 12);
    }
}

void menu_draw_value(void)
{
    int16 v;
    uint16 n;
    uint8 len;
    uint8 x;

    v = menu_get();
    oled_clear_line(12);
    OLED_ShowString(0, 12, "VAL:", 12);

    if(menu_idx == 1 || menu_idx == 2)
    {
        OLED_ShowChar(24, 12, (v < 0) ? '-' : '+', 12);
        OLED_ShowNum(30, 12, (uint32)((v < 0) ? -v : v), 1, 12);
    }
    else if(menu_idx == 11)
    {
        OLED_ShowString(24, 12, (v != 0) ? "ON " : "OFF", 12);
    }
    else
    {
        n = (uint16)v;
        len = 1;
        if(n >= 1000) len = 4;
        else if(n >= 100) len = 3;
        else if(n >= 10) len = 2;

        OLED_ShowNum(24, 12, (uint32)n, len, 12);
        x = (uint8)(24 + len * 6);

        if(menu_idx == 7 || menu_idx == 8)
        {
            OLED_ShowString(x, 12, "cm", 12);
        }
        else if(menu_idx == 9)
        {
            OLED_ShowString(x, 12, "us", 12);
        }
        else if(menu_idx == 10)
        {
            OLED_ShowString(x, 12, "s", 12);
        }
    }
}

void menu_draw_live(void)
{
    uint8  i;
    uint8  m;
    u8     buf[8];
    uint16 d;

    oled_clear_line(24);
    d = g_distance;

    OLED_ShowString(0, 24, "D:", 12);
    if(d > 500)
    {
        OLED_ShowString(18, 24, "---", 12);
    }
    else
    {
        OLED_ShowNum(18, 24, (uint32)d, 3, 12);
    }

    OLED_ShowString(42, 24, "cm G:", 12);
    m = track_mask();
    for(i = 0; i < 5; i++)
    {
        buf[i] = (m & (uint8)(1 << i)) ? '1' : '0';
    }
    buf[5] = 0;
    OLED_ShowString(66, 24, buf, 12);
}

void menu_show_static(void)
{
    OLED_Clear();
    OLED_ShowString(0, 0, "SET ", 12);
    OLED_ShowNum(24, 0, (uint32)(menu_idx + 1), 2, 12);
    OLED_ShowString(36, 0, "/12 ", 12);
    OLED_ShowString(60, 0, menu_name(menu_idx), 12);

    OLED_ShowString(0, 36, "K2:+   HOLD K2:-", 12);
    OLED_ShowString(0, 48, "K1:NEXT HOLD:SAVE", 12);

    menu_draw_value();
    menu_draw_live();
    OLED_Refresh();
}

/* 进入参数菜单，从第一项开始显示 */
void menu_enter(void)
{
    menu_mode = 1;
    menu_idx = 0;
    menu_show_static();
}

/* 保存参数并退出菜单 */
void menu_exit_save(void)
{
    uint8 ok;

    ok = cfg_save();
    menu_mode = 0;

    OLED_Clear();
    if(ok)
    {
        OLED_ShowString(0, 0, "SAVED OK", 12);
    }
    else
    {
        OLED_ShowString(0, 0, "SAVE FAIL", 12);
    }
    OLED_ShowString(0, 24, "K1: START", 12);
    OLED_Refresh();
    delay_ms(600);
}

/* ================================================================
 * 上电选择界面两步走：
 *   ① 选赛道：K1 切 A INNER(内圈) / B OUTER(外圈)，K2 确认下一步
 *   ② 选停车时间：K1 每次 +5 秒（超过 120 回到 0 = 手动放行），K2 确认开跑
 *   任一步 15 秒无操作即沿用当前设置结束，避免答辩时卡在选单
 * ================================================================ */
static void track_select_draw(uint8 sel)
{
    OLED_Clear();
    OLED_ShowString(0, 0, "1/2 ROUTE", 12);
    OLED_ShowString(0, 16, (sel == 0) ? ">A INNER" : " A INNER", 12);
    OLED_ShowString(0, 28, (sel == 1) ? ">B OUTER" : " B OUTER", 12);
    OLED_ShowString(0, 44, "K1:NEXT K2:OK", 12);
    OLED_Refresh();
}

static void dwell_select_draw(uint8 sec)
{
    OLED_Clear();
    OLED_ShowString(0, 0, "2/2 DWELL", 12);
    if(sec == 0)
    {
        OLED_ShowString(0, 16, "MANUAL", 12);
        OLED_ShowString(0, 28, "K2 RELEASE", 12);
    }
    else
    {
        OLED_ShowString(0, 16, "STOP ", 12);
        OLED_ShowNum(36, 16, (uint32)sec, 3, 12);
        OLED_ShowString(60, 16, "s", 12);
        OLED_ShowString(0, 28, "WAIT ARM", 12);
    }
    OLED_ShowString(0, 44, "K1:+5s K2:OK", 12);
    OLED_Refresh();
}

void track_select(void)
{
    uint8  sel;
    uint8  sec;
    uint8  ev;
    uint8  ok;
    uint8  changed;
    uint8  step;
    uint16 waited;
    uint8  redraw;

    sel = cfg_track;
    if(sel >= TRACK_COUNT) sel = 0;
    sec = cfg_dwell_s;
    if(sec > DWELL_MAX_S) sec = DWELL_MAX_S;

    step = 0;                   /* 0 = 选赛道，1 = 选停车时间 */
    waited = 0;
    redraw = 1;
    ok = 1;

    while(1)
    {
        if(redraw)
        {
            if(step == 0) track_select_draw(sel);
            else          dwell_select_draw(sec);
            redraw = 0;
        }

        delay_ms(5);
        waited += 5;
        ev = key_events();

        if(step == 0)
        {
            if((ev & KEY_K1_SHORT) || (ev & KEY_K1_LONG))
            {
                sel = (uint8)((sel + 1) % TRACK_COUNT);
                waited = 0;
                redraw = 1;
            }

            if((ev & KEY_K2_SHORT) || (ev & KEY_K2_LONG))
            {
                step = 1;           /* 进第二步：设停车时间 */
                waited = 0;
                redraw = 1;
            }
        }
        else
        {
            if((ev & KEY_K1_SHORT) || (ev & KEY_K1_LONG))
            {
                sec = (uint8)(sec + DWELL_STEP_S);
                if(sec > DWELL_MAX_S) sec = 0;  /* 超过上限回 0 = 手动 */
                waited = 0;
                redraw = 1;
            }

            if((ev & KEY_K2_SHORT) || (ev & KEY_K2_LONG))
            {
                break;              /* 确认，准备开跑 */
            }
        }

        if(waited >= 15000)         /* 15 秒不按：沿用当前设置 */
        {
            break;
        }
    }

    changed = 0;
    if(sel != cfg_track)
    {
        cfg_track = sel;
        track_apply(sel);
        changed = 1;
    }
    if(sec != cfg_dwell_s)
    {
        cfg_dwell_s = sec;
        changed = 1;
    }
    if(changed)
    {
        ok = cfg_save();        /* 只保存一次，赛道与停车时间一起进 EEPROM */
    }

    OLED_Clear();
    if(sel == 0)
    {
        OLED_ShowString(0, 0, "ROUTE: INNER", 12);
    }
    else
    {
        OLED_ShowString(0, 0, "ROUTE: OUTER", 12);
    }
    if(sec == 0)
    {
        OLED_ShowString(0, 16, "DWELL: MANUAL", 12);
    }
    else
    {
        OLED_ShowString(0, 16, "DWELL:", 12);
        OLED_ShowNum(42, 16, (uint32)sec, 3, 12);
        OLED_ShowString(66, 16, "s", 12);
    }
    if(ok)
    {
        OLED_ShowString(0, 28, "SAVED OK", 12);
    }
    else
    {
        OLED_ShowString(0, 28, "SAVE FAIL", 12);
    }
    OLED_ShowString(0, 44, "K1: START", 12);
    OLED_Refresh();
    delay_ms(600);
}

/* ================================================================
 * OLED
 * ================================================================ */
void oled_show(uint8 run)
{
    uint8  m;
    uint8  i;
    u8     buf[8];
    uint16 d;

    m = track_mask();
    d = g_distance;

    if(run)
    {
        OLED_ShowString(0, 0, "RUN ", 12);
    }
    else
    {
        OLED_ShowString(0, 0, "STOP", 12);
    }

    if(g_blocked)
    {
        OLED_ShowString(42, 0, "WAIT", 12);
    }
    else
    {
        OLED_ShowString(42, 0, "GO  ", 12);
    }
    /* 路径：A = 内圈（小环），B = 外圈（大环），与上电选择界面保持一致 */
    OLED_ShowString(84, 0, (cur_track == 0) ? "R:A" : "R:B", 12);

    OLED_ShowString(0, 12, "D:", 12);
    if(d > 500)
    {
        OLED_ShowString(18, 12, "---", 12);
    }
    else
    {
        OLED_ShowNum(18, 12, (uint32)d, 3, 12);
    }
    OLED_ShowString(42, 12, "cm", 12);
    /* 已停靠站点数，答辩演示时能直接看到循环次数 */
    if(cfg_station_en)
    {
        OLED_ShowString(66, 12, "S:", 12);
        OLED_ShowNum(78, 12, (uint32)g_station_cnt, 2, 12);
    }
    else
    {
        OLED_ShowString(66, 12, "S--", 12);
    }

    buf[0] = 'G';
    buf[1] = ':';
    for(i = 0; i < 5; i++)
    {
        buf[2 + i] = (m & (uint8)(1 << i)) ? '1' : '0';
    }
    buf[7] = 0;
    OLED_ShowString(0, 24, buf, 12);

    OLED_ShowString(0, 36, "K1:RUN K1H:SET", 12);
    OLED_ShowString(0, 48, "K2H:ROUTE", 12);

    OLED_Refresh();
}

/* 站点停车（装卸货）界面，left_s = 剩余秒数，0xFFFF 表示等 K2 手动放行 */
void oled_show_dwell(uint16 left_s)
{
    OLED_Clear();
    OLED_ShowString(0, 0, "LOADING", 12);
    OLED_ShowString(0, 12, "STATION", 12);
    OLED_ShowNum(48, 12, (uint32)g_station_cnt, 2, 12);

    if(left_s == 0xFFFF)
    {
        OLED_ShowString(0, 24, "K2: RELEASE", 12);
    }
    else
    {
        /* 显示剩余秒，3 位数够到 120 秒 */
        OLED_ShowString(0, 24, "NEXT IN ", 12);
        OLED_ShowNum(48, 24, (uint32)left_s, 3, 12);
        OLED_ShowString(66, 24, "s", 12);
    }

    OLED_ShowString(0, 36, "CAR READY", 12);   /* 同时 P2.2 输出高电平给机械臂 */
    OLED_ShowString(0, 48, "K1H:SET", 12);
    OLED_Refresh();
}

/* ================================================================
 * 主函数
 * ================================================================ */
void main(void)
{
    uint16 now_ms = 0;
    uint16 t_ctrl = 0;
    uint16 t_sample = 0;
    uint16 t_ui = 0;
    uint16 t_dwell = 0;             /* 站点等待里 1 秒节拍 */
    uint16 dwell_s = 0;             /* 本站已等待的秒数（秒计数，
                                     * 不用 秒数*1000 的毫秒差，避免
                                     * 停车时间 >65 秒时 uint16 溢出） */

    uint8 run = 0;                  /* 上电先 STOP，按 K1 启动，测试更安全 */
    uint8 dwell = 0;                /* 1 = 已在站点停稳，正在装卸货 */
    uint8 ev;

    board_init();
    cfg_load();                     /* 先从 EEPROM 读参数，无效则用默认值 */

    motor_init();
    servo_init();
    track_init();
    hcsr04_init();

    P3M0 |= 0x20;                   /* LED = P3.5 推挽 */
    P3M1 &= ~0x20;
    LED = 1;                        /* 低电平亮，先灭 */

    STATION_OUT_M0 |= STATION_OUT_MASK;   /* 到位信号脚设推挽输出 */
    STATION_OUT_M1 &= (uint8)~STATION_OUT_MASK;
    STATION_OUT = 0;

    OLED_Init1();
    OLED_ColorTurn(0);
    OLED_DisplayTurn(0);
    track_select();                 /* 上电两步选：先内/外圈，再停车时间 */
    cur_track = cfg_track;          /* 交替从选定这一圈开始 */
    oled_show(0);
    delay_ms(300);

    while(1)
    {
        delay_ms(5);
        now_ms += 5;

        ev = key_events();

        /* STOP 状态长按 K2：不重启也能重新选路径 */
        if(!menu_mode && !run && !dwell && (ev & KEY_K2_LONG))
        {
            track_select();
            cur_track = cfg_track;      /* 重选后从新轨道开始交替 */
            oled_show(0);
            continue;
        }

        /* ---------------- 参数菜单 ---------------- */
        if(menu_mode)
        {
            if(ev & KEY_K1_LONG)
            {
                menu_exit_save();
                run = 0;
            }
            else
            {
                if(ev & KEY_K1_SHORT)
                {
                    menu_idx++;
                    if(menu_idx >= MENU_CNT) menu_idx = 0;
                    menu_show_static();
                }
                if(ev & KEY_K2_SHORT)
                {
                    menu_step(1);
                    menu_draw_value();
                    OLED_Refresh();
                }
                if(ev & KEY_K2_LONG)
                {
                    menu_step(-1);
                    menu_draw_value();
                    OLED_Refresh();
                }
            }

            /* 菜单里仍然测距，D 值可实时看，方便标定 STOP/RESUME */
            if((uint16)(now_ms - t_sample) >= AVOID_PERIOD_MS)
            {
                t_sample = now_ms;
                avoid_poll();
            }
            if((uint16)(now_ms - t_ui) >= 200)
            {
                t_ui = now_ms;
                if(menu_mode)
                {
                    menu_draw_live();
                    OLED_Refresh();
                }
            }

            motor_set(0);
            servo_set(cfg_center_us);
            LED = 1;
            continue;
        }

        /* ---------------- 站点停靠：装卸货等待（指导书流水线） ---------------- */
        if(dwell)
        {
            motor_set(0);
            servo_set(cfg_center_us);
            STATION_OUT = 1;                    /* 高电平告诉机械臂：车已到位 */
            LED = (uint8)((now_ms / 300) & 1);  /* 慢闪，表示等待装卸 */

            /* 秒计数，1 秒一格，停车时间再长也不会溢出 */
            if((uint16)(now_ms - t_dwell) >= 1000)
            {
                t_dwell += 1000;
                if(dwell_s < 60000) dwell_s++;
            }

            if(ev & KEY_K1_LONG)                /* 等待中也能进菜单改参数 */
            {
                dwell = 0;
                STATION_OUT = 0;
                LED = 1;
                menu_enter();
                continue;
            }

            if(ev & KEY_K1_SHORT)               /* 想中断本次运货：按 K1 回 STOP */
            {
                dwell = 0;
                run = 0;
                STATION_OUT = 0;
                LED = 1;
                oled_show(0);
                continue;
            }

            if(cfg_dwell_s == 0)
            {
                if(ev & KEY_K2_SHORT)           /* 手动放行：装好货按 K2 */
                {
                    dwell = 0;
                    route_next_lap();           /* 放行即换另一圈 */
                    STATION_OUT = 0;
                    LED = 1;
                }
            }
            else if(dwell_s >= (uint16)cfg_dwell_s)
            {
                dwell = 0;                      /* 定时到，自动继续运货 */
                route_next_lap();               /* 放行即换另一圈 */
                STATION_OUT = 0;
                LED = 1;
            }

            if((uint16)(now_ms - t_sample) >= AVOID_PERIOD_MS)
            {
                t_sample = now_ms;
                avoid_poll();
            }

            if((uint16)(now_ms - t_ui) >= 200)
            {
                t_ui = now_ms;
                if(cfg_dwell_s == 0)
                {
                    oled_show_dwell(0xFFFF);
                }
                else
                {
                    oled_show_dwell((cfg_dwell_s > dwell_s)
                                    ? (uint16)(cfg_dwell_s - dwell_s) : 0);
                }
            }
            continue;
        }

        /* ---------------- 正常运行 ---------------- */
        if(ev & KEY_K1_SHORT)
        {
            run = (uint8)(!run);
            if(run)
            {
                /* 每次启动都从选定轨道开始，并把该圈参数装回来
                 * （上一轮交替可能停在内圈，参数也被换成了内圈的） */
                if(cur_track != cfg_track)
                {
                    cur_track = cfg_track;
                    track_apply(cur_track);
                }
                track_start_reset();    /* 每次启动重新给一次切点选择机会 */
            }
        }
        if(ev & KEY_K1_LONG)
        {
            run = 0;
            motor_set(0);
            servo_set(cfg_center_us);
            LED = 1;
            menu_enter();
            continue;
        }

        /* 60ms 测一次正前方；STOP 状态也测，OLED 才有 D 值可看 */
        if((uint16)(now_ms - t_sample) >= AVOID_PERIOD_MS)
        {
            t_sample = now_ms;
            avoid_poll();
        }

        if(run)
        {
            if(avoid_blocked())
            {
                motor_set(0);       /* 刹车等待 */
                LED = 0;            /* 报警灯亮 */
            }
            else
            {
                LED = 1;
                /* 5ms 一次循迹控制 */
                if((uint16)(now_ms - t_ctrl) >= 5)
                {
                    t_ctrl = now_ms;
                    station_poll();             /* 先判站点，用上一周期的五路采样 */
                    track_control();

                    if(g_station_hit)           /* 刚跨过站点标记线，就地停车装卸 */
                    {
                        g_station_hit = 0;
                        motor_set(0);
                        servo_set(cfg_center_us);
                        dwell = 1;
                        dwell_s = 0;            /* 本站等待秒数清零 */
                        t_dwell = now_ms;
                        LED = 0;
                        continue;
                    }
                }
            }
        }
        else
        {
            motor_set(0);
            servo_set(cfg_center_us);
            LED = 1;
        }

        /* 200ms 刷一次屏，避免 OLED 的 20ms 刷新拖慢控制 */
        if((uint16)(now_ms - t_ui) >= 200)
        {
            t_ui = now_ms;
            oled_show(run);
        }
    }
}


