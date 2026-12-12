/* =====================================================================
 * 六自由度机械臂 搬运控制程序（最终版）
 * 芯片：STC8H8K64U-45I-PDIP40
 * 库：逐飞 STC8H 开源库 V1.9.2，Keil C51
 *
 * 功能：
 *   1. SERVO 手动页：K2 选择关节，K3/K4 以 25 μs 为一步增减脉宽；
 *   2. TEACH 示教页：K2 选择 12 个示教项，K3 保存当前姿态，K4 走到点位；
 *   3. RUN 运行页：K2 启动单次循环，K3/K4 调整 8 档走位速度；
 *   4. AUTO 自动页：E18-D80NK 检测工件，按 13 个状态完成取放；
 *   5. 示教点和速度档写入 EEPROM，掉电保存。
 *
 * 按键：
 *   K1 短按切页，K1 长按切换手动/自动；
 *   K2 选择关节/示教项、启动单次循环、自动待命时手动触发；
 *   K3/K4 调整脉宽、保存、走位、调整速度档。
 *   K1~K4 为功能键；板上第 5 个轻触键为硬件复位，不占用 GPIO。
 *
 * 硬件连接：
 *   6 路 50 Hz 舵机：P2.2、P2.1、P2.0、P3.4、P1.7、P3.3；
 *   E18-D80NK 光电：P4.4（H3 第 3 针 GD_D1，低电平有效）；
 *   OLED：0.96 英寸 12864，IIC，SSD1315，地址 0x78；
 *   LED：P3.5，低电平点亮。
 *
 * 供电：
 *   机械臂舵机由 8.5 V/3 A 可调恒压源独立供电，地与单片机共地；
 *   TBS2701 标称 6~7 V，8.5 V 仅用于短时调试，连续运行应降到 6~7 V。
 *
 * 控制流程：
 *   IDLE → APP → GRABUP → GRAB → CLOSE → LIFT → MID → OVER
 *   → PLACE → OPEN → PLACEUP → RET → HOME → IDLE。
 *   手爪开合只在 CLOSE/OPEN 两个状态单独动作，走位途中保持爪态；
 *   每段走位用 S 曲线同步插补，起停为零速，减少舵机冲击。
 *
 * EEPROM：
 *   0x0000 起 126 字节保存 10 个姿态点 + 2 个手爪脉宽；
 *   0x0200 起 8 字节保存速度档位；两页互不影响。
 *
 * 说明：本文件只保留当前最终版，不再记录历史版本。
 * ===================================================================== */

#include "headfile.h"


/* ---------------- 硬件引脚（沿用例程定义） ---------------- */
#define LED      P35

#define Servor0  PWM2P_P22      /* 底座旋转   S0 */
#define Servor1  PWM6_P21      /* 大臂       S1 */
#define Servor2  PWM1P_P20      /* 小臂       S2 */
#define Servor3  PWM8_P34      /* 腕部       S3 */
#define Servor4  PWM5_P17      /* 腕部回转   S4 */
#define Servor5  PWM7_P33      /* 手爪       S5（默认，可改 CLAW_IDX） */

#define K1 P10
#define K2 P11
#define K3 P16
#define K4 P13

/* ---------------- 光电传感器 ---------------- */
#define PHOTO_PIN        P44    /* H3 第 3 针 GD_D1；换针位改这里
                                 * GD_D2=P42 GD_D3=P41 GD_D4=P37 GD_D5=P36 */
#define PHOTO_ACTIVE_LOW 1      /* 1=低电平表示有物体（NPN/常开，默认）
                                 * 传感器是常闭型或 PNP 型就改成 0       */

/* ---------------- 可调参数（编译期） ---------------- */
#define CLAW_IDX         5      /* 哪一路舵机是手爪（Servor0~5 → 0~5） */
#define SERVO_MIN_US     500    /* 舵机脉宽下限 */
#define SERVO_MAX_US     2500    /* 舵机脉宽上限 */
#define ADJ_STEP_US      25     /* 手动调关节的步进，单位 μs；
                                 * 长按 K3/K4 可连发快速走完 */
/* 走位速度运行期 8 档可调（见 spd_tab[]），编译期不再定死。
 * 默认档 0 = 200 μs/s（最慢）；档位越大走得越快。 */
#define SPD_LEVELS       8      /* 速度档总数 */
#define SPD_DEF_IDX      0      /* 上电默认档：0=200us/s */
#define MOVE_MIN_MS      150    /* 单段轨迹最短时长（保证缓起缓停可见） */
#define MOVE_MAX_MS      10500  /* 单段轨迹最长时长：必须容得下最慢档
                                 * 200us/s 的满行程 10000ms，否则降速
                                 * 会被这个上限吃掉 */
#define MOVE_SETTLE_MS   0      /* 到位停稳时间，0 = 段间不停顿；
                                 * 末端摆动明显时可设 80~150 ms */
#define CLAW_SETTLE_MS   400    /* 爪子开合后的等待：合爪/张爪不是移动段，
                                 * 要给爪指真正夹紧/松开的时间；
                                 * 否则夹不牢就抬臂会掉件。嫌慢可改 250 */
#define CLAW_MOVE_MS     500    /* 手爪单独开/合一次的时间：爪不跟手臂插补，
                                 * 按固定 500 ms 缓开缓合；太快会"啪"一声夹，
                                 * 太慢则一轮变长，可在 300~800 之间调 */
#define PHOTO_TRIG_MS    300    /* 光电连续在场 300 ms 即触发；
                                 * 0.3 s 用于滤掉车头驶过时的瞬时遮挡，
                                 * 想更灵敏可改 100，想更稳可改 500 */
#define KEY_LONG_MS      1000   /* K1 长按阈值 */
#define KEY_REPEAT_DELAY 400    /* K3/K4 长按多久开始连发 */
#define KEY_REPEAT_MS    100    /* K3/K4 连发间隔 */

/* ---------------- EEPROM 布局（magic 0xA9 / 126 字节）
 * [0]       magic 0xA9
 * [1..12]   HOME    (row0)  6 路 x uint16（低字节在前）
 * [13..24]  APP     (row1)  HOME→GRAB 接近过渡位
 * [25..36]  GRAB    (row2)
 * [37..48]  LIFT    (row3)
 * [49..60]  MID     (row4)  运输过渡位
 * [61..72]  OVER    (row5)  放置上方位
 * [73..84]  PLACE   (row6)
 * [85..96]  RET     (row7)  回程过渡位
 * [97..108] GRABUP  (row8)  抓取上方 8~10cm（屏幕 D3）
 * [109..120]PLACEUP (row9)  放置后抬升（屏幕 D9）
 * [121..122] CLAW_OPEN  uint16
 * [123..124] CLAW_CLOSE uint16
 * [125]     校验和（[1..124] 累加和的低 8 位）
 *
 * 兼容性：逐级自动迁移，迁移后立即写回新格式，旧点位不作废——
 *   ① magic 0xA8 / 102 字节：前 8 个姿态原样搬，
 *      GRABUP 复制 GRAB、PLACEUP 复制 PLACE（上电后补教两者即可）；
 *   ② magic 0xA7 / 90 字节：7 点按下标搬到 row0/2..7，
 *      APP 取 HOME 与 GRAB 中点，GRABUP/PLACEUP 复制 GRAB/PLACE。
 */
#define ARM_EEPROM_ADDR  0x0000
#define ARM_EEPROM_MAGIC 0xA9
#define ARM_EEPROM_LEN   126
#define ARM_EEPROM_MAGIC_PREV 0xA8  /* 上一版布局，用于自动迁移 */
#define ARM_EEPROM_LEN_PREV   102
#define ARM_EEPROM_MAGIC_OLD 0xA7   /* 更早布局，用于自动迁移 */
#define ARM_EEPROM_LEN_OLD   90

/* ---------------- 速度档 EEPROM（单独一页 0x0200）
 * 点位区在 0x0000（一页 512 字节），速度档放 0x0200 那一页，
 * 两者互不影响：改速度不会擦掉点位，改点位也不会动速度档。
 * [0]      magic 0x5C
 * [1]      档位 0~7（对应 spd_tab[] 下标）
 * [2..6]   保留 0
 * [7]      校验和（[1..6] 累加和的低 8 位）
 * ------------------------------------------------------------------- */
#define SPD_EEPROM_ADDR  0x0200
#define SPD_EEPROM_MAGIC 0x5C
#define SPD_EEPROM_LEN   8

/* ---------------- 点位编号 ---------------- */
#define WP_HOME  0
#define WP_APP   1     /* HOME→GRAB 接近过渡位 */
#define WP_GRAB  2
#define WP_LIFT  3
#define WP_MID   4     /* 运输过渡位 */
#define WP_OVER  5     /* 放置上方位 */
#define WP_PLACE 6
#define WP_RET   7     /* 回程过渡位 */
#define WP_CLAWO 8
#define WP_CLAWC 9
#define WP_GRABUP  10  /* 抓取上方（D3 正上方 8~10cm，屏幕 D11） */
#define WP_PLACEUP 11  /* 放置后抬升（D7 正上方，屏幕 D12） */
#define WP_COUNT 12    /* 示教项总数 = 10 个姿态点 + 2 个手爪值 */
#define WP_POSES 10    /* 姿态点数（wp 数组行数） */

/* ---------------- 自动状态机 ---------------- */
#define AS_IDLE  0     /* 待命：张爪等待传感器 */
#define AS_APP   1     /* 移向接近位 */
#define AS_GRAB  2     /* 移向抓取位 */
#define AS_CLOSE 3     /* 合爪 */
#define AS_LIFT  4     /* 抓取抬升位 */
#define AS_MID   5     /* 运输过渡位 */
#define AS_OVER  6     /* 放置上方位 */
#define AS_PLACE 7     /* 移向放置位 */
#define AS_OPEN  8     /* 张爪放下 */
#define AS_RET   9     /* 回程过渡位 */
#define AS_HOME  10    /* 回初始位 */
#define AS_GRABUP  11  /* 移向抓取上方（APP→GRAB 之间的垂直下降前位） */
#define AS_PLACEUP 12  /* 放置后抬升（OPEN→RET 之间先离件再走） */

/* ---------------- 全局状态 ---------------- */
static uint8  code servo_tab[6] = {Servor0, Servor1, Servor2,
                                   Servor3, Servor4, Servor5};
static uint8  code k_mask[4]    = {0x01, 0x02, 0x40, 0x08}; /* P1 口四键 */

static uint16 djnum[6];            /* 当前 6 路脉宽（us） */
static uint16 tgt[6];              /* 运动目标（us），插补引擎驱动 */
static uint16 wp[WP_POSES][6];      /* 10 个姿态点，行号见 wp_row() */
static uint16 claw_open;           /* 手爪张开脉宽 */
static uint16 claw_close;          /* 手爪闭合脉宽 */

/* 走位速度 8 档表（μs/s，数越大越快） */
static uint16 code spd_tab[SPD_LEVELS] = {
    200, 250, 300, 400, 500, 600, 800, 1000
};
static uint8  spd_sel   = SPD_DEF_IDX;  /* 当前档位下标 0~7 */
static uint16 move_rate = 200;          /* 当前生效速度（us/s），move_tick 用 */
static uint8  spd_dirty = 0;            /* 1=档位改了还没写 EEPROM */
static uint16 spd_timer = 0;            /* 改档后的延时计数（20ms 单位） */

static uint8  mode_auto = 0;       /* 0=手动 1=自动 */
static uint8  mmode = 0;           /* 手动子页 0=SERVO 1=TEACH 2=RUN */
static uint8  servo_sel = 0;      /* SERVO 页当前关节 0~5 */
static uint8  teach_sel = 0;      /* TEACH 页当前序号 0~11，实际点位查 teach_order */
static uint8  astate = AS_IDLE;   /* 自动状态 */
static uint8  auto_once = 0;      /* 1=单次测试（RUN 页发起） */
static uint16 auto_cnt = 0;      /* 已搬运次数 */
static uint16 photo_ms = 0;       /* 传感器连续有效时长 */
static uint8  trig_armed = 1;     /* 1=可以触发下一轮；
                                   * 0=本轮已做，等车开走（光电灭）才重新武装，
                                   * 防止车停着不走时机械臂连着抓空气 */
static uint8  obj_now = 0;       /* 传感器当前读数（含消抖后） */
static uint8  move_done = 1;      /* 运动引擎到位标志 */
static uint16 settle_ms = 0;      /* 到位后累计停留时间 */

/* 同步 S 曲线轨迹状态（算法说明见 move_tick 前注释） */
static uint16 cmd_tgt[6];         /* 已规划进轨迹的目标（用于侦测 tgt 变化） */
static uint16 mov_start[6];       /* 本段轨迹各关节起点 */
static int16  mov_delta[6];      /* 本段轨迹各关节增量 = 目标 - 起点 */
static uint16 mov_T_ms = 1;      /* 本段轨迹总时长 ms */
static uint16 mov_t_ms = 0;      /* 本段轨迹已进行 ms */
static uint8  mov_active = 0;     /* 1=轨迹进行中 */
static uint8  save_flash = 0;    /* 保存成功的提示倒计时 */

/* ---------------- 按键事件 ---------------- */
static uint8 ev_k1s = 0;   /* K1 短按 */
static uint8 ev_k1l = 0;   /* K1 长按 */
static uint8 ev_k2  = 0;
static uint8 ev_k3  = 0;   /* 含长按连发 */
static uint8 ev_k4  = 0;   /* 含长按连发 */

static uint8  k_state[4];     /* 0=松 1=按下已消抖 2=已触发长按 */
static uint8  k_dbcnt[4];     /* 消抖计数（2ms 单位） */
static uint16 k_hold[4];      /* 按住时长 ms */
static uint16 k_rep[4];       /* 连发间隔计数 ms */

/* =====================================================================
 * EEPROM：读出/保存全部点位
 * 写法与循迹避障工程一致：iap_init → erase_page → 逐字节 write → idle
 * ===================================================================== */
/* 示教项逻辑编号 → wp 数组行号；两个手爪值项返回 0xFF
 *   HOME/APP/GRAB/LIFT/MID/OVER/PLACE/RET → row0~7
 *   GRABUP → row8，PLACEUP → row9；CLAWO/CLAWC 不入 wp
 *   屏幕上的 D1~D12 是 teach_order 的显示顺序，和这里的逻辑编号不是一回事：
 *   D1=HOME、D2=APP、D3=GRABUP、D4=GRAB、D5=LIFT、D6=MID、
 *   D7=OVER、D8=PLACE、D9=PLACEUP、D10=RET、D11=CLAWO、D12=CLAWC。 */
static uint8 wp_row(uint8 idx)
{
    if(idx < WP_CLAWO)    return idx;
    if(idx == WP_GRABUP)  return 8;
    if(idx == WP_PLACEUP) return 9;
    return 0xFF;
}

/* 无有效 EEPROM 时，把姿态点和手爪脉宽置为中间值 */
static void arm_defaults(void)
{
    uint8 i, j;
    for(i = 0; i < WP_POSES; i++)
    {
        for(j = 0; j < 6; j++) wp[i][j] = 1500;
    }
    claw_open  = 1600;     /* 这三个是占位值，装好后用示教页定 */
    claw_close = 1000;
}

static uint8 arm_save(void);            /* 旧格式迁移后写回用，前置声明 */

static uint8 arm_load(void)
{
    uint8  b[ARM_EEPROM_LEN];
    uint8  i, j, sum;
    uint16 *pv;
    uint8  *pb;

    iap_init();
    iap_read_bytes(ARM_EEPROM_ADDR, b, ARM_EEPROM_LEN);
    iap_idle();

    /* ---- 兼容迁移①：旧布局（magic 0xA8 / 102 字节）
     *      旧 [1..96] 与新 [1..96] 完全同序（都是 8 个姿态），原样搬；
     *      旧爪值在 [97..100]，搬到新 [121..124]；
     *      GRABUP 复制 GRAB、PLACEUP 复制 PLACE 作默认值（上电后补教）。
     *      迁移完立即写回新格式，之后上电就不再走这段。 ---- */
    if(b[0] == ARM_EEPROM_MAGIC_PREV)
    {
        sum = 0;
        for(i = 1; i < ARM_EEPROM_LEN_PREV - 1; i++) sum += b[i];
        if(sum != b[ARM_EEPROM_LEN_PREV - 1]) return 0;

        for(i = 0; i < 8 * 6; i++)          /* 8 个姿态：旧新同序 */
        {
            pb = &b[1 + i * 2];
            wp[i / 6][i % 6] = (uint16)pb[0] | ((uint16)pb[1] << 8);
        }
        for(j = 0; j < 6; j++)
        {
            wp[8][j] = wp[WP_GRAB][j];      /* GRABUP 暂取 GRAB 姿态 */
            wp[9][j] = wp[WP_PLACE][j];     /* PLACEUP 暂取 PLACE 姿态 */
        }
        claw_open  = (uint16)b[97]  | ((uint16)b[98]  << 8);
        claw_close = (uint16)b[99]  | ((uint16)b[100] << 8);

        arm_save();                         /* 迁移结果写回新格式 */
        return 1;
    }

    /* ---- 兼容迁移②：更早布局（magic 0xA7 / 90 字节）
     *      旧 [1..84] 为 7 个点位（HOME GRAB LIFT MID OVER PLACE RET）
     *      按 旧0→row0、旧1→row2 … 旧6→row7 搬移；APP 取 HOME 与 GRAB
     *      的中点作默认值。 ---- */
    if(b[0] == ARM_EEPROM_MAGIC_OLD)
    {
        sum = 0;
        for(i = 1; i < ARM_EEPROM_LEN_OLD - 1; i++) sum += b[i];
        if(sum != b[ARM_EEPROM_LEN_OLD - 1]) return 0;

        for(i = 0; i < 7; i++)              /* i = 旧点位号 */
        {
            uint8 row = (i == 0) ? WP_HOME : (uint8)(i + 1);
            for(j = 0; j < 6; j++)
            {
                pb = &b[1 + (i * 6 + j) * 2];
                wp[row][j] = (uint16)pb[0] | ((uint16)pb[1] << 8);
            }
        }
        for(j = 0; j < 6; j++)              /* APP 取 HOME/GRAB 中点 */
        {
            wp[WP_APP][j] = (uint16)(((uint32)wp[WP_HOME][j]
                                    + (uint32)wp[WP_GRAB][j]) / 2);
        }
        for(j = 0; j < 6; j++)
        {
            wp[8][j] = wp[WP_GRAB][j];
            wp[9][j] = wp[WP_PLACE][j];
        }

        claw_open  = (uint16)b[85] | ((uint16)b[86] << 8);
        claw_close = (uint16)b[87] | ((uint16)b[88] << 8);

        arm_save();                         /* 迁移结果写回新格式 */
        return 1;
    }

    if(b[0] != ARM_EEPROM_MAGIC) return 0;
    sum = 0;
    for(i = 1; i < ARM_EEPROM_LEN - 1; i++) sum += b[i];
    if(sum != b[ARM_EEPROM_LEN - 1]) return 0;

    pv = &wp[0][0];
    pb = &b[1];
    for(i = 0; i < WP_POSES * 6; i++)
    {
        pv[i] = (uint16)pb[i * 2] | ((uint16)pb[i * 2 + 1] << 8);
    }
    claw_open  = (uint16)b[121] | ((uint16)b[122] << 8);
    claw_close = (uint16)b[123] | ((uint16)b[124] << 8);
    return 1;
}

/* 把当前 12 个示教项写入 EEPROM，返回 1 表示写入成功 */
static uint8 arm_save(void)
{
    uint8  b[ARM_EEPROM_LEN];
    uint8  i, sum = 0;
    uint16 *pv;
    uint8  *pb;

    b[0] = ARM_EEPROM_MAGIC;
    pv = &wp[0][0];
    pb = &b[1];
    for(i = 0; i < WP_POSES * 6; i++)
    {
        pb[i * 2]     = (uint8)(pv[i] & 0xFF);
        pb[i * 2 + 1] = (uint8)(pv[i] >> 8);
    }
    b[121] = (uint8)(claw_open  & 0xFF);
    b[122] = (uint8)(claw_open  >> 8);
    b[123] = (uint8)(claw_close & 0xFF);
    b[124] = (uint8)(claw_close >> 8);
    for(i = 1; i < ARM_EEPROM_LEN - 1; i++) sum += b[i];
    b[ARM_EEPROM_LEN - 1] = sum;

    iap_init();
    iap_erase_page(ARM_EEPROM_ADDR);
    for(i = 0; i < ARM_EEPROM_LEN; i++)
    {
        iap_write_bytes((uint16)(ARM_EEPROM_ADDR + i), &b[i], 1);
    }
    iap_idle();
    return (iap_get_cmd_state() == 0) ? 1 : 0;
}

/* =====================================================================
 * 速度档存取（单独一页 0x0200，与点位区完全隔离）
 * ===================================================================== */
static uint8 spd_load(void)
{
    uint8 b[SPD_EEPROM_LEN];
    uint8 i, sum = 0;

    iap_init();
    iap_read_bytes(SPD_EEPROM_ADDR, b, SPD_EEPROM_LEN);
    iap_idle();

    if(b[0] != SPD_EEPROM_MAGIC) return 0;
    for(i = 1; i < SPD_EEPROM_LEN - 1; i++) sum += b[i];
    if(sum != b[SPD_EEPROM_LEN - 1]) return 0;
    if(b[1] >= SPD_LEVELS) return 0;

    spd_sel   = b[1];
    move_rate = spd_tab[spd_sel];
    return 1;
}

static uint8 spd_save(void)
{
    uint8 b[SPD_EEPROM_LEN];
    uint8 i, sum = 0;

    for(i = 0; i < SPD_EEPROM_LEN; i++) b[i] = 0;
    b[0] = SPD_EEPROM_MAGIC;
    b[1] = spd_sel;
    for(i = 1; i < SPD_EEPROM_LEN - 1; i++) sum += b[i];
    b[SPD_EEPROM_LEN - 1] = sum;

    iap_init();
    iap_erase_page(SPD_EEPROM_ADDR);
    for(i = 0; i < SPD_EEPROM_LEN; i++)
    {
        iap_write_bytes((uint16)(SPD_EEPROM_ADDR + i), &b[i], 1);
    }
    iap_idle();
    return (iap_get_cmd_state() == 0) ? 1 : 0;
}

/* 调一档：dir>0 加快、dir<0 放慢；到头就不动（不绕圈） */
static void spd_step(int8 dir)
{
    uint8 old = spd_sel;

    if(dir > 0)
    {
        if(spd_sel < SPD_LEVELS - 1) spd_sel++;
    }
    else
    {
        if(spd_sel > 0) spd_sel--;
    }
    if(spd_sel != old)
    {
        move_rate = spd_tab[spd_sel];
        spd_dirty = 1;          /* 延时 1 秒再写 EEPROM，见主循环 */
        spd_timer = 0;
    }
}

/* =====================================================================
 * 运动引擎：多关节时间同步 S 曲线轨迹（GitHub 开源算法移植）
 *
 * 算法出处：
 *  1) JorgeDeLosSantos/moro（Python 机器人学库）joint_trapezoidal_trajectory
 *     的架构思想：所有关节共享同一个归一化进度 s(t)，各关节按
 *     p_i(t) = start_i + delta_i * s(t) 同步插补，联合空间走直线、
 *     同时起步同时到位，时长由行程最大的关节决定。
 *  2) Locoduino/SlowMotionServo（Arduino 舵机缓动库）SMSSmooth 轨迹：
 *     s(t) = (1 - cos(pi * t/T)) / 2，起停速度为零、中部平滑加减速，
 *     专为开环舵机缓动设计。
 *
 * 两者结合后的固件实现（8051 无 FPU，纯定点）：
 *  - S_TAB[65]：s(u)*32768 的余弦查表（u = k/64），相邻线性插值；
 *  - move_tick 每 20ms：u = t/T（Q15），s = S_TAB 插值，
 *    djnum[i] = start[i] + delta[i]*s >> 15；
 *  - 对外接口不变：任何代码只管改 tgt[]，本引擎侦测到 tgt 变化就
 *    以当前实际位置为起点自动规划新轨迹（轨迹中途改目标也能平滑衔接）；
 *  - 相比恒速步进：起停速度突跳→零速起停（软起软停），
 *    各关节先后到位→同步到位，峰值电流与到位过冲显著降低。
 * ===================================================================== */

/* S_TAB[k] = (1-cos(pi*k/64))/2 * 32768，k=0..64，Q15 定点余弦表 */
static uint16 code S_TAB[65] = {
      0,   20,   79,  177,  315,  491,  705,  958,
   1247, 1573, 1935, 2331, 2761, 3224, 3719, 4244,
   4799, 5381, 5990, 6624, 7282, 7961, 8661, 9379,
  10114,10864,11628,12403,13188,13980,14778,15580,
  16384,17188,17990,18788,19580,20365,21140,21904,
  22654,23389,24107,24807,25486,26144,26778,27387,
  27969,28524,29049,29544,30007,30437,30833,31195,
  31521,31810,32063,32277,32453,32591,32689,32748,
  32768
};

/* u15 ∈ [0,32768) → S(u15/32768)*32768，查表 + 线性插值 */
static uint16 scurve_val(uint16 u15)
{
    uint8  k;
    uint16 rem, s0, s1;
    if(u15 >= 32768) return 32768;
    k   = (uint8)(u15 >> 9);              /* 表索引 0..63 */
    rem = u15 & 0x01FF;                   /* 段内小数 0..511 */
    s0  = S_TAB[k];
    s1  = S_TAB[k + 1];
    return s0 + (uint16)(((uint32)(s1 - s0) * rem) >> 9);
}

/* 把第 i 路脉宽换算成 PWM 占空比并输出 */
static void servo_out(uint8 i)
{
    pwm_duty((PWMCH_enum)servo_tab[i], djnum[i] / 2);
}

static void move_tick(void)
{
    uint8 i;
    uint16 u15, s;
    uint16 maxd, ad, clawd;

    /* ---- 侦测 tgt 是否被外部更新（wp_load / 状态机直接赋值）---- */
    for(i = 0; i < 6; i++)
    {
        if(tgt[i] != cmd_tgt[i]) break;
    }
    if(i < 6)                             /* 有新目标 → 重新规划轨迹 */
    {
        maxd  = 0;                                   /* 手臂 5 轴最大行程 */
        clawd = 0;                                   /* 手爪行程（单独算） */
        for(i = 0; i < 6; i++)
        {
            mov_start[i] = djnum[i];                     /* 从实际位置出发 */
            mov_delta[i] = (int16)tgt[i] - (int16)djnum[i];
            cmd_tgt[i]   = tgt[i];
            ad = (mov_delta[i] < 0) ? -mov_delta[i] : mov_delta[i];
            if(i == CLAW_IDX) clawd = ad;   /* 爪子不计入手臂行程，
                                             * 否则爪的小行程会被手臂的
                                             * 大行程拖成同一段时间 */
            else if(ad > maxd) maxd = ad;
        }
        if(maxd == 0 && clawd > 0)
        {
            /* 只有爪子动（合爪/张爪）：按固定 CLAW_MOVE_MS 缓开缓合。
             * 若按手臂的 200us/s 算，600us 的爪行程要算成 3 秒，太拖 */
            mov_T_ms = CLAW_MOVE_MS;
        }
        else
        {
            /* 时长 = 最大行程 / 平均速度，限幅 [MOVE_MIN_MS, MOVE_MAX_MS]
             * 速度取当前档 move_rate（RUN 页 K3/K4 可改） */
            mov_T_ms = (uint16)((((uint32)maxd * 1000) + move_rate / 2)
                                / move_rate);
            if(maxd == 0)                mov_T_ms = 1;
            else if(mov_T_ms < MOVE_MIN_MS) mov_T_ms = MOVE_MIN_MS;
            else if(mov_T_ms > MOVE_MAX_MS) mov_T_ms = MOVE_MAX_MS;
        }
        mov_t_ms   = 0;
        mov_active = (maxd > 0) || (clawd > 0);
    }

    /* ---- 执行轨迹 ---- */
    if(mov_active)
    {
        move_done = 0;
        settle_ms = 0;
        mov_t_ms += 20;
        if(mov_t_ms >= mov_T_ms)          /* 到时：精确落位 */
        {
            for(i = 0; i < 6; i++)
            {
                djnum[i] = tgt[i];
                servo_out(i);
            }
            mov_active = 0;
        }
        else                              /* 中途：按 S 曲线取中间点 */
        {
            u15 = (uint16)(((uint32)mov_t_ms * 32768) / mov_T_ms);
            s  = scurve_val(u15);
            for(i = 0; i < 6; i++)
            {
                djnum[i] = (uint16)(mov_start[i]
                          + (int16)(((int32)mov_delta[i] * (int32)s) >> 15));
                servo_out(i);
            }
        }
    }
    else
    {
        move_done = 1;
        if(settle_ms < 60000) settle_ms += 20;
    }
}

/* 把某点位的值装进目标（姿态点只装 5 个手臂轴，第 6 路手爪不动）
 * 为什么手爪不一起装：wp 行里虽然也存了示教当时那一路的爪值，但那是
 * "示教姿势快照"，不是流程要的爪态。若一起装进目标，插补引擎会让爪子
 * 跟着手臂行程同步缓动——走向抓取位时爪还没到位就夹紧了（夹空），
 * 合爪后走向抬升位又被拉回"张开"的旧值，件就半路掉了。
 * 现在爪只由 AS_CLOSE / AS_OPEN 两个动作段显式开合，且等手臂停稳才开始。 */
static void wp_load(uint8 idx)
{
    uint8 i, r = wp_row(idx);
    if(r != 0xFF)
    {
        for(i = 0; i < 6; i++)
        {
            if(i == CLAW_IDX) continue;      /* 手爪不参与手臂走位 */
            tgt[i] = wp[r][i];
        }
    }
    else if(idx == WP_CLAWO) tgt[CLAW_IDX] = claw_open;
    else                     tgt[CLAW_IDX] = claw_close;
}

/* 手动直接改一路（不走插补，改完目标同步，避免切模式时跳变） */
static void servo_adjust(uint8 i, int16 delta)
{
    int16 v = (int16)djnum[i] + delta;
    if(v < SERVO_MIN_US) v = SERVO_MIN_US;
    if(v > SERVO_MAX_US) v = SERVO_MAX_US;
    djnum[i] = (uint16)v;
    tgt[i] = (uint16)v;
    servo_out(i);
}

/* =====================================================================
 * 自动状态机（每 20ms 调一次）
 * 自动序列：待命(张爪) → 接近位 → 抓取上方 → 抓取位 → 合爪
 *           → 抓取抬升 → 运输过渡 → 放置上方 → 放置位 → 张爪
 *           → 放置后抬升 → 回程过渡 → 初始位
 * 时序：AS_CLOSE / AS_OPEN 两个状态是"纯爪动作"，进入时手臂
 *           已经停稳（上一状态 move_done），爪按 CLAW_MOVE_MS 开合，
 *           再等 CLAW_SETTLE_MS 夹稳/松脱；其余 11 个走位状态一律
 *           不碰爪子，所以 AS_LIFT~AS_PLACE 全程保持夹紧、
 *           AS_IDLE~AS_GRAB 全程保持张开，绝不会半路换爪态
 * ===================================================================== */
/* 读 E18-D80NK，按 PHOTO_ACTIVE_LOW 统一成 1=有工件 */
static uint8 photo_read(void)
{
#if PHOTO_ACTIVE_LOW
    return (PHOTO_PIN == 0) ? 1 : 0;
#else
    return (PHOTO_PIN != 0) ? 1 : 0;
#endif
}

/* 自动状态名，供 OLED 显示 */
static char *state_name(uint8 s)
{
    switch(s)
    {
        case AS_IDLE:  return "WAIT ";
        case AS_APP:   return "APP  ";
        case AS_GRAB:  return "GRAB ";
        case AS_CLOSE: return "CLOSE";
        case AS_LIFT:  return "LIFT ";
        case AS_MID:   return "MID  ";
        case AS_OVER:  return "OVER ";
        case AS_PLACE: return "PLACE";
        case AS_OPEN:  return "OPEN ";
        case AS_RET:   return "RET  ";
        case AS_GRABUP:  return "GUP  ";
        case AS_PLACEUP: return "PUP  ";
        default:       return "HOME ";
    }
}

static void auto_poll(void)
{
    obj_now = photo_read();

    switch(astate)
    {
        case AS_IDLE:
            /* 待命时保持手爪张开 */
            tgt[CLAW_IDX] = claw_open;

            if(obj_now)
            {
                if(photo_ms < 60000) photo_ms += 20;
            }
            else
            {
                photo_ms = 0;
                /* 车开走了（光电灭），重新允许下一轮触发。
                 * 沿触发+锁存：车停在工位期间只做一轮，不会连抓 */
                trig_armed = 1;
            }

            /* 车到位连续 PHOTO_TRIG_MS 且手爪已张开到位，先去接近位 */
            if(trig_armed && photo_ms >= PHOTO_TRIG_MS && move_done)
            {
                trig_armed = 0;              /* 锁存：本轮做完前不再触发 */
                astate = AS_APP;
                wp_load(WP_APP);
            }
            break;

        case AS_APP:       /* 移向接近过渡位（HOME→GRAB 之间） */
            if(move_done && settle_ms >= MOVE_SETTLE_MS)
            {
                astate = AS_GRABUP;
                wp_load(WP_GRABUP);
            }
            break;

        case AS_GRABUP:    /* 移向抓取上方（D3 正上方，先到高处） */
            if(move_done && settle_ms >= MOVE_SETTLE_MS)
            {
                astate = AS_GRAB;
                wp_load(WP_GRAB);
            }
            break;

        case AS_GRAB:      /* 移向抓取位 */
            if(move_done && settle_ms >= MOVE_SETTLE_MS)
            {
                astate = AS_CLOSE;
                tgt[CLAW_IDX] = claw_close;
            }
            break;

        case AS_CLOSE:     /* 合爪 */
            if(move_done && settle_ms >= CLAW_SETTLE_MS)
            {
                astate = AS_LIFT;
                wp_load(WP_LIFT);
            }
            break;

        case AS_LIFT:      /* 抓取抬升位 */
            if(move_done && settle_ms >= MOVE_SETTLE_MS)
            {
                astate = AS_MID;
                wp_load(WP_MID);
            }
            break;

        case AS_MID:       /* 运输过渡位 */
            if(move_done && settle_ms >= MOVE_SETTLE_MS)
            {
                astate = AS_OVER;
                wp_load(WP_OVER);
            }
            break;

        case AS_OVER:      /* 放置上方位 */
            if(move_done && settle_ms >= MOVE_SETTLE_MS)
            {
                astate = AS_PLACE;
                wp_load(WP_PLACE);
            }
            break;

        case AS_PLACE:     /* 移向放置位 */
            if(move_done && settle_ms >= MOVE_SETTLE_MS)
            {
                astate = AS_OPEN;
                tgt[CLAW_IDX] = claw_open;
            }
            break;

        case AS_OPEN:      /* 张爪放下 */
            if(move_done && settle_ms >= CLAW_SETTLE_MS)
            {
                astate = AS_PLACEUP;
                wp_load(WP_PLACEUP);
            }
            break;

        case AS_PLACEUP:   /* 放置后垂直抬升（先离件再走，防带出） */
            if(move_done && settle_ms >= MOVE_SETTLE_MS)
            {
                astate = AS_RET;
                wp_load(WP_RET);
            }
            break;

        case AS_RET:       /* 回程过渡位 */
            if(move_done && settle_ms >= MOVE_SETTLE_MS)
            {
                astate = AS_HOME;
                wp_load(WP_HOME);
            }
            break;

        case AS_HOME:      /* 回初始位 */
            if(move_done && settle_ms >= MOVE_SETTLE_MS)
            {
                auto_cnt++;
                if(auto_cnt > 99) auto_cnt = 99;
                photo_ms = 0;
                astate = AS_IDLE;
                /* 单次测试：做完一轮退回手动 */
                if(auto_once)
                {
                    mode_auto = 0;
                    auto_once = 0;
                    mmode = 2;
                }
            }
            break;

        default:
            astate = AS_IDLE;
            break;
    }
}

/* 从任意状态进入自动模式 */
static void enter_auto(uint8 once)
{
    uint8 i;
    mode_auto = 1;
    auto_once = once;
    astate = AS_IDLE;
    photo_ms = 0;
    trig_armed = 1;                     /* 进自动即可触发 */
    for(i = 0; i < 6; i++) tgt[i] = djnum[i];   /* 保持当前位置 */
}

/* 退出自动模式（保持当前位置，直接停住） */
static void exit_auto(void)
{
    uint8 i;
    mode_auto = 0;
    auto_once = 0;
    for(i = 0; i < 6; i++) tgt[i] = djnum[i];
}

/* =====================================================================
 * 按键扫描（2ms 调一次，非阻塞）
 * 四键都在 P1 口：K1=P1.0 K2=P1.1 K3=P1.6 K4=P1.3
 * ===================================================================== */
static void key_scan(void)
{
    uint8 i;
    uint8 p = P1;

    for(i = 0; i < 4; i++)
    {
        uint8 pressed = ((p & k_mask[i]) == 0);

        if(pressed)
        {
            if(k_state[i] == 0)
            {
                if(++k_dbcnt[i] >= 5)          /* 10ms 消抖 */
                {
                    k_state[i] = 1;
                    k_hold[i] = 0;
                    k_rep[i] = 0;
                }
            }
            else if(k_state[i] == 1)
            {
                if(k_hold[i] < 60000) k_hold[i] += 2;

                /* K3/K4 长按连发（调关节用） */
                if(i >= 2 && k_hold[i] >= KEY_REPEAT_DELAY)
                {
                    k_rep[i] += 2;
                    if(k_rep[i] >= KEY_REPEAT_MS)
                    {
                        k_rep[i] = 0;
                        if(i == 2) ev_k3 = 1;
                        else      ev_k4 = 1;
                    }
                }
                /* K1 长按 */
                if(i == 0 && k_hold[i] >= KEY_LONG_MS)
                {
                    k_state[i] = 2;
                    ev_k1l = 1;
                }
            }
        }
        else
        {
            k_dbcnt[i] = 0;
            if(k_state[i] == 1)               /* 短按：松手才生效 */
            {
                if(i == 0)      ev_k1s = 1;
                else if(i == 1) ev_k2  = 1;
                else if(i == 2) ev_k3  = 1;
                else            ev_k4  = 1;
            }
            k_state[i] = 0;
        }
    }
}

/* =====================================================================
 * OLED 界面（12 号字，五行 y=0/12/24/36/48）
 * ===================================================================== */
/* 示教页按搬运流程顺序排列，K2 从 D1 按到 D12 正好走完一轮：
 *   D1=HOME 待命   D2=APP  接近    D3=GRABUP 抓取上方  D4=GRAB 抓取
 *   D5=LIFT 抬升   D6=MID  运输    D7=OVER   放置上方  D8=PLACE 放置
 *   D9=PLACEUP 放置后抬升        D10=RET   回程
 *   D11=CLAWO 爪开值             D12=CLAWC 爪合值
 * 这里只决定翻页顺序和屏幕显示名，EEPROM 存储顺序不变。 */
static uint8 code teach_order[WP_COUNT] = {
    WP_HOME, WP_APP, WP_GRABUP, WP_GRAB, WP_LIFT, WP_MID,
    WP_OVER, WP_PLACE, WP_PLACEUP, WP_RET, WP_CLAWO, WP_CLAWC
};

static char *teach_name(uint8 sel)
{
    switch(sel)
    {
        case 0:  return "D1 ";
        case 1:  return "D2 ";
        case 2:  return "D3 ";
        case 3:  return "D4 ";
        case 4:  return "D5 ";
        case 5:  return "D6 ";
        case 6:  return "D7 ";
        case 7:  return "D8 ";
        case 8:  return "D9 ";
        case 9:  return "D10";
        case 10: return "D11";
        default: return "D12";
    }
}

/* ---------------------------------------------------------------------
 * OLED 免闪高速刷新（三个改动的原因）：
 *  1. 例程 OLED_Clear() 清缓存后还会立刻推一屏空白（内部调
 *     OLED_Refresh()），每 200ms 白屏一次 → 整屏闪烁。这里只清
 *     GRAM 缓存、不推送，从根上消除闪烁。
 *  2. 例程 OLED_Refresh() 每个字节一次独立 I2C 事务（Start+地址+
 *     控制字节+数据+Stop），整屏 1048 字节约 88ms。这里改成每页
 *     一次突发事务（1 个控制字节带 128 个数据字节），整屏约 28ms，
 *     快 3 倍。
 *  3. 刷屏周期 200ms → 100ms，数值更新跟手。
 * --------------------------------------------------------------------- */
extern u8 xdata OLED_GRAM[144][8];       /* oled.c 中的显示缓存 */

static void oled_buf_clear(void)        /* 只清缓存，不碰 I2C */
{
    uint8 i, n;
    for(i = 0; i < 8; i++)
        for(n = 0; n < 128; n++)
            OLED_GRAM[n][i] = 0;
}

static void oled_refresh_fast(void)     /* 逐页突发写，替代 OLED_Refresh */
{
    uint8 page, n;
    for(page = 0; page < 8; page++)
    {
        /* 页地址 + 列起始：三条命令合并成一次事务 */
        I2C_Start();
        Send_Byte(0x78);        I2C_WaitAck();
        Send_Byte(0x00);        I2C_WaitAck();
        Send_Byte(0xB0 + page); I2C_WaitAck();
        Send_Byte(0x00);        I2C_WaitAck();
        Send_Byte(0x10);        I2C_WaitAck();
        I2C_Stop();

        /* 数据突发：一个控制字节 0x40 带整页 128 字节 */
        I2C_Start();
        Send_Byte(0x78);        I2C_WaitAck();
        Send_Byte(0x40);        I2C_WaitAck();
        for(n = 0; n < 128; n++)
        {
            Send_Byte(OLED_GRAM[n][page]);
            I2C_WaitAck();
        }
        I2C_Stop();
    }
}

static void oled_show(void)
{
    oled_buf_clear();                    /* 原来是 OLED_Clear()：会推空白帧导致闪 */

    if(mode_auto)
    {
        OLED_ShowString(0, 0, "AUTO  C:", 12);
        OLED_ShowNum(54, 0, auto_cnt, 2, 12);
        /* 右上角常驻当前速度档，方便判断现在跑的是第几档 */
        OLED_ShowString(72, 0, "S", 12);
        OLED_ShowNum(78, 0, spd_sel + 1, 1, 12);
        OLED_ShowString(0, 12, "ST:", 12);
        OLED_ShowString(24, 12, state_name(astate), 12);
        OLED_ShowString(0, 24, "OBJ:", 12);
        OLED_ShowString(36, 24, obj_now ? "YES" : "NO ", 12);
        if(auto_once) OLED_ShowString(60, 24, "(TST)", 12);
        OLED_ShowString(0, 36, "K2:RUN", 12);
        /* ARM 指示：Y 已武装等车来 / N 锁存中(车未离开) */
        OLED_ShowString(72, 36, trig_armed ? "ARM:Y" : "ARM:N", 12);
        OLED_ShowString(0, 48, "K1-LONG:MANUAL", 12);
    }
    else
    {
        switch(mmode)
        {
            case 0:     /* SERVO 手动调关节 */
                OLED_ShowString(0, 0, "MANUAL: SERVO", 12);
                OLED_ShowString(0, 12, "J:", 12);
                OLED_ShowNum(18, 12, servo_sel, 1, 12);
                OLED_ShowString(30, 12, "P:", 12);
                OLED_ShowNum(48, 12, djnum[servo_sel], 4, 12);
                OLED_ShowString(0, 24, "K2:SEL K3:+ K4:-", 12);
                OLED_ShowString(0, 36, "HOLD K3/K4:FAST", 12);
                OLED_ShowString(0, 48, "K1:PAGE K1L:AUTO", 12);
                break;

            case 1:     /* TEACH 示教 */
                OLED_ShowString(0, 0, "MANUAL: TEACH", 12);
                OLED_ShowString(0, 12, "PT:", 12);
                OLED_ShowString(24, 12, teach_name(teach_sel), 12);
                if(wp_row(teach_order[teach_sel]) == 0xFF)
                {
                    OLED_ShowString(0, 24, "P:", 12);
                    OLED_ShowNum(18, 24,
                        (teach_order[teach_sel] == WP_CLAWO) ? claw_open : claw_close,
                        4, 12);
                }
                else
                {
                    OLED_ShowString(0, 24, "SAVE 6 AXIS", 12);
                }
                OLED_ShowString(0, 36, "K3:SAVE K4:GO", 12);
                if(save_flash)
                {
                    OLED_ShowString(84, 36, "OK", 12);
                }
                OLED_ShowString(0, 48, "K2:PT K1:PAGE", 12);
                break;

            default:    /* RUN 单次测试 + 速度档调节 */
                OLED_ShowString(0, 0, "MANUAL:RUN", 12);
                OLED_ShowString(66, 0, "C:", 12);
                OLED_ShowNum(78, 0, auto_cnt, 2, 12);
                OLED_ShowString(0, 12, "K2:START CYCLE", 12);
                OLED_ShowString(0, 24, "SPD", 12);           /* 档位/8 速度 */
                OLED_ShowNum(18, 24, spd_sel + 1, 1, 12);
                OLED_ShowString(24, 24, "/8", 12);
                OLED_ShowNum(42, 24, move_rate, 4, 12);
                OLED_ShowString(66, 24, "us/s", 12);
                OLED_ShowString(0, 36, "K3:+ K4:-", 12);     /* 满行程约几秒 */
                OLED_ShowString(60, 36, "T:", 12);
                {
                    uint16 ts = (uint16)((2000 + move_rate / 2) / move_rate);
                    if(ts >= 10)
                    {
                        OLED_ShowNum(72, 36, ts, 2, 12);
                        OLED_ShowString(84, 36, "s", 12);
                    }
                    else
                    {
                        OLED_ShowNum(72, 36, ts, 1, 12);
                        OLED_ShowString(78, 36, "s", 12);
                    }
                }
                OLED_ShowString(0, 48, "K1:PAGE K1L:AUTO", 12);
                break;
        }
    }
    oled_refresh_fast();                 /* 原来是 OLED_Refresh()：逐字节事务，慢 3 倍 */
}

/* =====================================================================
 * 事件处理
 * ===================================================================== */
static void handle_events(void)
{
    /* K1 长按：手/自动切换 */
    if(ev_k1l)
    {
        if(mode_auto) exit_auto();
        else          enter_auto(0);
    }

    /* K1 短按：手动切子页 */
    if(ev_k1s && !mode_auto)
    {
        mmode++;
        if(mmode >= 3) mmode = 0;
    }

    /* K2 */
    if(ev_k2)
    {
        if(mode_auto)
        {
            /* 自动模式下手动触发一轮（传感器故障时测试用） */
            if(astate == AS_IDLE)
            {
                astate = AS_APP;
                wp_load(WP_APP);
            }
        }
        else if(mmode == 0)
        {
            servo_sel++;
            if(servo_sel >= 6) servo_sel = 0;
        }
        else if(mmode == 1)
        {
            teach_sel++;
            if(teach_sel >= WP_COUNT) teach_sel = 0;
        }
        else
        {
            enter_auto(1);          /* RUN 页：单次测试 */
        }
    }

    /* K3：SERVO 页 +50us；TEACH 页保存 */
    if(ev_k3 && !mode_auto)
    {
        if(mmode == 0)
        {
            servo_adjust(servo_sel, ADJ_STEP_US);
        }
        else if(mmode == 1)
        {
            uint8 idx = teach_order[teach_sel];
            uint8 r   = wp_row(idx);
            if(r != 0xFF)
            {
                uint8 j;
                for(j = 0; j < 6; j++) wp[r][j] = djnum[j];
            }
            else if(idx == WP_CLAWO) claw_open  = djnum[CLAW_IDX];
            else                     claw_close = djnum[CLAW_IDX];

            if(arm_save()) save_flash = 50;    /* 50×20ms=1 秒提示 */
        }
        else
        {
            spd_step(1);                       /* RUN 页加快一档 */
        }
    }

    /* K4：SERVO 页 -50us；TEACH 页走到选中点位；RUN 页放慢一档 */
    if(ev_k4 && !mode_auto)
    {
        if(mmode == 0)
        {
            servo_adjust(servo_sel, -ADJ_STEP_US);
        }
        else if(mmode == 1)
        {
            wp_load(teach_order[teach_sel]);   /* 插补引擎自动走过去 */
        }
        else
        {
            spd_step(-1);                      /* RUN 页放慢一档 */
        }
    }

    ev_k1s = 0; ev_k1l = 0; ev_k2 = 0; ev_k3 = 0; ev_k4 = 0;
}

/* =====================================================================
 * 主函数
 * ===================================================================== */
void main(void)
{
    uint8  t20 = 0;      /* 20ms 计数 */
    uint8  t200 = 0;     /* 200ms 计数 */
    uint16 tled = 0;     /* LED 闪烁计数 */
    uint8  i;

    board_init();                       /* 库必需，勿删 */

    /* 6 路 50Hz 舵机全部初始化到 HOME 位
     * 注意：不初始化电机 PWM（本程序不用电机），避免 PWM 分组互相改频率 */
    if(!arm_load()) arm_defaults();
    spd_load();                         /* 恢复上次速度档（无记录则默认 0） */
    move_rate = spd_tab[spd_sel];
    for(i = 0; i < 6; i++)
    {
        djnum[i] = wp[WP_HOME][i];
        tgt[i] = djnum[i];
        pwm_init((PWMCH_enum)servo_tab[i], 50, djnum[i] / 2);
    }

    /* 光电传感器脚拉高（准双向口输入） */
    PHOTO_PIN = 1;

    /* OLED */
    OLED_Init1();
    OLED_ColorTurn(0);
    OLED_DisplayTurn(0);

    LED = 1;                             /* 灭 */

    while(1)
    {
        key_scan();                      /* 每 2ms */

        if(++t20 >= 10)                  /* 每 20ms：运动+状态机 */
        {
            t20 = 0;
            move_tick();
            if(mode_auto) auto_poll();
            if(save_flash) save_flash--;
            /* 改档满 1 秒才写 EEPROM，连按跳档只落盘一次 */
            if(spd_dirty)
            {
                if(++spd_timer >= 50)
                {
                    spd_dirty = 0;
                    spd_save();
                }
            }
        }

        if(++t200 >= 50)                 /* 每 100ms：刷屏+LED（原 200ms） */
        {
            t200 = 0;
            oled_show();

            tled += 100;
            if(mode_auto)
            {
                if(astate == AS_IDLE)    /* 待命慢闪，运行常亮 */
                {
                    LED = (tled % 800 < 400) ? 0 : 1;
                }
                else
                {
                    LED = 0;
                }
            }
            else
            {
                LED = 1;
            }
        }

        handle_events();
        delay_ms(2);
    }
}
