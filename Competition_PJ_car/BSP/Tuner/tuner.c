/*===========================================================================
 * 按键快捷调参模块 — 实现
 *===========================================================================*/
#include "tuner.h"
#include "track_control.h"
#include "app_motor.h"
#include "lcd.h"
#include "key.h"
#include <string.h>
#include <stdio.h>

/*===========================================================================
 * 参数描述符 — 统一用 int32_t 存储所有值 (float 存为 *100 取整)
 *===========================================================================*/
typedef struct {
    const char *name;       /* 显示名 (≤5字符) */
    int32_t     val;        /* 当前值 (float*100) */
    int32_t     backup;     /* 进入时的备份 */
    int32_t     v_min;      /* 最小值 (float*100) */
    int32_t     v_max;      /* 最大值 (float*100) */
    int32_t     v_step;     /* 步进 (float*100) */
    uint8_t     is_float;   /* 0=int/bool, 1=float*100 */
} TunerParam;

/*===========================================================================
 * 状态
 *===========================================================================*/
static uint8_t       tu_mode   = TUNE_NONE;
static uint8_t       tu_page   = 0;
static uint8_t       tu_cursor = 0;
static uint8_t       tu_last_page   = 255;  /* 显示缓存 */
static uint8_t       tu_last_cursor = 255;
static int32_t       tu_last_vals[32];
static TunerParam   *tu_params = NULL;
static uint8_t       tu_count  = 0;
static const char   *tu_title  = "";
#define PARAMS_PER_PAGE  7

/*===========================================================================
 * 各模式参数表 (全用 int32_t 存值, float*100)
 *===========================================================================*/

/* ---- K1 ---- */
static TunerParam k1_params[] = {
    {"Kp",   425, 425, 0, 2000, 25, 0},
    {"Kd",   500, 500, 0, 2000, 25, 0},
    {"StKp", 300, 300, 0, 2000, 25, 0},
    {"StKd", 500, 500, 0, 2000, 25, 0},
    {"SwTh",  80,  80, 1,  350, 10, 0},
    {"TrLo",  20,  20, 0,  350,  5, 0},
    {"TrHi", 160, 160, 0,  350,  5, 0},
    {"DFlt",   3,   3, 0,    8,  1, 0},
    {"DAdp",   1,   1, 0,    1,  1, 0},
    {"Crv%",  50,  50, 0,  100,  5, 0},
    {"Nois",  30,  30, 0,  255,  5, 0},
    {"ShEn",   1,   1, 0,    1,  1, 0},
    {"ShZ",  250, 250, 0,  500, 10, 0},
    {"Sh%",   30,  30, 0,  100,  5, 0},
    {"ShDt", 100, 100, 0,  255, 10, 0},
    /* page 2 (续) */
    {"WdEn",   1,   1, 0,    1,  1, 0},
    {"WdTh",  80,  80, 0,  255, 10, 0},
    {"WdCn",   3,   3, 1,    8,  1, 0},
    {"WdMs",2000,2000, 0,10000,500, 0},
    {"YwEn",   0,   0, 0,    1,  1, 0},
    {"YwTh",35000,35000,0,72000,500, 1},  /* float*100 */
};

/* ---- K2 (float值*100存) ---- */
static TunerParam k2_params[] = {
    {"TSpd", 250,  250,  0,  2000,  25, 0},
    {"Acc",    2,    2,  1,    50,   1, 0},
    {"Dec",    2,    2,  1,    50,   1, 0},
    {"MxAc",  15,   15,  1,   100,   5, 1}, /* *100 → 0.01~1.00 */
    {"DetM",   1,    1,  0,     1,   1, 0},
    {"EThr",  50,   50,  0,   350,   5, 0},
    {"ECfm",   8,    8,  1,    50,   1, 0},
    {"GThr",1000, 1000,100,  9000, 100, 1}, /* *100 → 1.00~90.00° */
    {"GCfm",   5,    5,  1,    50,   1, 0},
    {"Mono",   0,    0,  0,     1,   1, 0},
    {"WdMs",2000, 2000,  0, 10000, 500, 0},
};

/* ---- K3 ---- */
static TunerParam k3_params[] = {
    {"TSpd", 400,  400,  0,  2000,  25, 0},
    {"Acc",    3,    3,  1,    50,   1, 0},
    {"Dec",    8,    8,  1,    50,   1, 0},
    {"MxAc",  15,   15,  1,   100,   5, 1}, /* *100 */
    {"YwTh",35000,35000,0, 72000, 500, 1},  /* *100 → 0~720.00° */
    {"WdTh",  80,   80,  0,   255,  10, 0},
    {"WdCn",   3,    3,  1,     8,   1, 0},
    {"WdMs",2000, 2000,  0, 10000, 500, 0},
};

/* ---- K4 PID ---- */
static TunerParam k4_params[] = {
    {"dL",   70,  70, 0,  500, 10, 0},
    {"dR",   70,  70, 0,  500, 10, 0},
    {"PKp",   0,   0, 0, 5000, 50, 0},
    {"PKi",   0,   0, 0, 2000, 10, 0},
    {"PKd",   0,   0, 0, 5000, 50, 0},
};

/*===========================================================================
 * 初始化 & 进出
 *===========================================================================*/
void Tuner_Init(void) { tu_mode = TUNE_NONE; }
bool Tuner_IsActive(void) { return tu_mode != TUNE_NONE; }
uint8_t Tuner_GetMode(void) { return tu_mode; }

static void _load_current_values(void)
{
    if (tu_mode == TUNE_K2) {
        k2_params[0].val  = StraightMode_GetTargetSpeed();
        k2_params[1].val  = StraightMode_GetAccelStep();
        k2_params[2].val  = StraightMode_GetDecelStep();
        k2_params[3].val  = (int32_t)(StraightMode_GetMaxAccel() * 100.0f);
        k2_params[4].val  = StraightMode_GetCurveDetectMode();
        k2_params[5].val  = StraightMode_GetCurveErrorThreshold();
        k2_params[6].val  = StraightMode_GetCurveConfirmTicks();
        k2_params[7].val  = (int32_t)(StraightMode_GetGyroAngleThreshold() * 100.0f);
        k2_params[8].val  = StraightMode_GetGyroAngleConfirmTicks();
        k2_params[9].val  = StraightMode_GetMonotonicCheck() ? 1 : 0;
        k2_params[10].val = Track_Get_WideLineMaskMs();
        for (uint8_t i = 0; i < tu_count; i++)
            tu_params[i].backup = tu_params[i].val;
        return;
    }
    if (tu_mode == TUNE_K3) {
        k3_params[0].val = LapMode_GetTargetSpeed();
        k3_params[1].val = LapMode_GetAccelStep();
        k3_params[2].val = LapMode_GetDecelStep();
        k3_params[3].val = (int32_t)(LapMode_GetMaxAccel() * 100.0f);
        k3_params[4].val = (int32_t)(LapMode_GetYawThreshold() * 100.0f);
        k3_params[5].val = LapMode_GetWideLineThreshold();
        k3_params[6].val = LapMode_GetWideLineMinCount();
        k3_params[7].val = LapMode_GetWideMaskMs();
        for (uint8_t i = 0; i < tu_count; i++)
            tu_params[i].backup = tu_params[i].val;
        return;
    }
    if (tu_mode == TUNE_K1) {
        k1_params[0].val  = Track_Get_Kp();
        k1_params[1].val  = Track_Get_Kd();
        k1_params[2].val  = Track_Get_StraightKp();
        k1_params[3].val  = Track_Get_StraightKd();
        k1_params[4].val  = Track_Get_SwitchThreshold();
        k1_params[5].val  = Track_Get_TransitionLow();
        k1_params[6].val  = Track_Get_TransitionHigh();
        k1_params[7].val  = Track_Get_DFilterStrength();
        k1_params[8].val  = Track_Get_DCurveAdaptive() ? 1 : 0;
        k1_params[9].val  = Track_Get_CurveSpeedReduce();
        k1_params[10].val = Track_Get_NoiseThreshold();
        k1_params[11].val = Track_Get_SharpTurnEnable() ? 1 : 0;
        k1_params[12].val = Track_Get_SharpZ();
        k1_params[13].val = Track_Get_SharpSpeedPct();
        k1_params[14].val = Track_Get_SharpDetectThreshold();
        k1_params[15].val = Track_Get_WideLineEnabled() ? 1 : 0;
        k1_params[16].val = Track_Get_WideLineThreshold();
        k1_params[17].val = Track_Get_WideLineMinCount();
        k1_params[18].val = Track_Get_WideLineMaskMs();
        k1_params[19].val = Track_Get_YawLapEnabled() ? 1 : 0;
        k1_params[20].val = (int32_t)(Track_Get_YawLapThreshold() * 100.0f);
    }
    else if (tu_mode == TUNE_K4) {
        k4_params[0].val = PID_GetDeadLeft();
        k4_params[1].val = PID_GetDeadRight();
        k4_params[2].val = PID_GetKp();
        k4_params[3].val = PID_GetKi();
        k4_params[4].val = PID_GetKd();
    }
    /* K2/K3 用硬编码默认值, 从 main.c 启动代码保持一致 */
    /* 备份当前值 */
    for (uint8_t i = 0; i < tu_count; i++)
        tu_params[i].backup = tu_params[i].val;
}

void Tuner_Enter(uint8_t mode)
{
    tu_mode   = mode;
    tu_page   = 0;
    tu_cursor = 0;
    tu_last_page   = 255;  /* 强制下次 Display 全刷 */
    tu_last_cursor = 255;

    LCD_Fill(0, 0, LCD_W, LCD_H, BLACK);  /* 清屏, 消除上次残留 */

    switch (mode) {
    case TUNE_K1: tu_params=k1_params; tu_count=21; tu_title="K1 Track"; break;
    case TUNE_K2: tu_params=k2_params; tu_count=11; tu_title="K2 Strt"; break;
    case TUNE_K3: tu_params=k3_params; tu_count=8;  tu_title="K3 Lap"; break;
    case TUNE_K4: tu_params=k4_params; tu_count=5;  tu_title="K4 PID"; break;
    default: tu_mode=TUNE_NONE; return;
    }
    _load_current_values();
}

void Tuner_Exit(void)
{
    bool ok = true;
    for (uint8_t i = 0; i < tu_count; i++) {
        if (tu_params[i].val < tu_params[i].v_min ||
            tu_params[i].val > tu_params[i].v_max) { ok = false; break; }
    }

    if (ok) {
        /* 写回生效 */
        if (tu_mode == TUNE_K1) {
            Track_SetSteeringGains(k1_params[0].val, k1_params[1].val);
            Track_SetStraightGains(k1_params[2].val, k1_params[3].val);
            Track_SetGainSwitchThreshold((int16_t)k1_params[4].val);
            Track_SetGainTransitionBand((int16_t)k1_params[5].val, (int16_t)k1_params[6].val);
            Track_SetDFilterStrength((uint8_t)k1_params[7].val);
            Track_SetDCurveAdaptive(k1_params[8].val != 0);
            Track_SetCurveSpeedReduce((uint8_t)k1_params[9].val);
            Track_SetNoiseThreshold((uint8_t)k1_params[10].val);
            Track_SetSharpTurnEnable(k1_params[11].val != 0);
            Track_SetSharpTurnParams(0, 0, (int16_t)k1_params[14].val,
                (int16_t)k1_params[12].val, (uint8_t)k1_params[13].val);
            Track_SetSharpDetectThreshold((int16_t)k1_params[14].val);
            Track_SetWideLineStopEnable(k1_params[15].val != 0);
            Track_SetWideLineParams((uint8_t)k1_params[16].val, (uint8_t)k1_params[17].val);
            Track_SetWideLineMaskMs((uint16_t)k1_params[18].val);
            Track_SetYawLapStopEnable(k1_params[19].val != 0);
            Track_SetYawLapThreshold(k1_params[20].val / 100.0f);
        }
        else if (tu_mode == TUNE_K2) {
            StraightMode_SetTargetSpeed((int16_t)k2_params[0].val);
            StraightMode_SetAccelStep((int16_t)k2_params[1].val);
            StraightMode_SetDecelStep((int16_t)k2_params[2].val);
            StraightMode_SetMaxAccel(k2_params[3].val / 100.0f);
            StraightMode_SetCurveDetectMode((uint8_t)k2_params[4].val);
            StraightMode_SetCurveErrorThreshold((int16_t)k2_params[5].val);
            StraightMode_SetCurveConfirmTicks((uint8_t)k2_params[6].val);
            StraightMode_SetGyroAngleThreshold(k2_params[7].val / 100.0f);
            StraightMode_SetGyroAngleConfirmTicks((uint8_t)k2_params[8].val);
            StraightMode_SetMonotonicCheck(k2_params[9].val != 0);
            Track_SetWideLineMaskMs((uint16_t)k2_params[10].val);
        }
        else if (tu_mode == TUNE_K3) {
            LapMode_SetTargetSpeed((int16_t)k3_params[0].val);
            LapMode_SetAccelStep((int16_t)k3_params[1].val);
            LapMode_SetDecelStep((int16_t)k3_params[2].val);
            LapMode_SetMaxAccel(k3_params[3].val / 100.0f);
            LapMode_SetYawThreshold(k3_params[4].val / 100.0f);
            LapMode_SetWideLineThreshold((uint8_t)k3_params[5].val);
            LapMode_SetWideLineMinCount((uint8_t)k3_params[6].val);
            LapMode_SetWideMaskMs((uint16_t)k3_params[7].val);
        }
        else if (tu_mode == TUNE_K4) {
            PID_SetDeadZone((int16_t)k4_params[0].val, (int16_t)k4_params[1].val);
            PID_Gains g = { k4_params[2].val, k4_params[3].val, k4_params[4].val, 204800, 1024000 };
            PID_SetGains(&g);
        }
        LCD_Fill(0,0,LCD_W,LCD_H,BLACK);
        LCD_ShowString(0,64,(const u8*)"OK",WHITE,BLACK,16,0);
    } else {
        for (uint8_t i = 0; i < tu_count; i++)
            tu_params[i].val = tu_params[i].backup;
        LCD_Fill(0,0,LCD_W,LCD_H,BLACK);
        LCD_ShowString(0,64,(const u8*)"ERR:RANGE",WHITE,BLACK,16,0);
    }
    tu_mode = TUNE_NONE;
}

/*===========================================================================
 * 显示 — 无指针操作, 纯int32_t
 *===========================================================================*/
void Tuner_Display(void)
{
    if (tu_mode == TUNE_NONE) return;
    uint8_t total_pages = (tu_count + PARAMS_PER_PAGE - 1) / PARAMS_PER_PAGE;
    char buf[17];
    uint8_t page_changed = (tu_page != tu_last_page);
    uint8_t cursor_changed = (tu_cursor != tu_last_cursor);
    uint8_t changed = page_changed || cursor_changed;

    uint8_t start = tu_page * PARAMS_PER_PAGE;
    uint8_t end   = start + PARAMS_PER_PAGE;
    if (end > tu_count) end = tu_count;

    /* 首次进入或翻页: 全刷 */
    if (page_changed || tu_last_page == 255) {
        LCD_Fill(0,0,LCD_W,LCD_H,BLACK);  /* 全屏清, 消除上一页残留 */
        sprintf(buf, "%s %d/%d", tu_title, tu_page+1, total_pages);
        LCD_ShowString(0, 0, (const u8*)buf, WHITE, BLACK, 16, 0);
        LCD_ShowString(0, (PARAMS_PER_PAGE+1)*16,
            (const u8*)"K2+ K4- K3> K1v", WHITE, BLACK, 16, 0);
    }

    for (uint8_t i = start; i < end; i++) {
        uint8_t row = i - start + 1;
        int32_t v = tu_params[i].val;

        if (!changed && v == tu_last_vals[i] && (i - start) != tu_cursor) continue;
        tu_last_vals[i] = v;

        if (tu_params[i].is_float)
            sprintf(buf, "%d.%s %d.%02d", i+1, tu_params[i].name,
                    (int)(v/100), (int)(v%100 < 0 ? -(v%100) : v%100));
        else if (tu_params[i].v_max == 1 && tu_params[i].v_min == 0)
            sprintf(buf, "%d.%s %s", i+1, tu_params[i].name, v ? "ON ":"OFF");
        else
            sprintf(buf, "%d.%s %d", i+1, tu_params[i].name, (int)v);

        uint16_t color = ((i - start) == tu_cursor) ? BLACK : WHITE;
        uint16_t bg    = ((i - start) == tu_cursor) ? WHITE : BLACK;
        /* 只清当前行再写 */
        LCD_Fill(0, row*16, LCD_W, row*16+16, BLACK);
        LCD_ShowString(0, row*16, (const u8*)buf, color, bg, 16, 0);
    }
    tu_last_page   = tu_page;
    tu_last_cursor = tu_cursor;
}

/*===========================================================================
 * 按键
 *===========================================================================*/
void Tuner_KeyPress(uint8_t key_id)
{
    if (tu_mode == TUNE_NONE) return;
    uint8_t total_pages = (tu_count + PARAMS_PER_PAGE - 1) / PARAMS_PER_PAGE;
    uint8_t idx = tu_page * PARAMS_PER_PAGE + tu_cursor;
    if (idx >= tu_count) { tu_cursor = 0; tu_page = 0; return; }

    if (key_id == KEY_ID_K2) {
        tu_params[idx].val += tu_params[idx].v_step;
        if (tu_params[idx].val > tu_params[idx].v_max)
            tu_params[idx].val = tu_params[idx].v_max;
    }
    else if (key_id == KEY_ID_K4) {
        tu_params[idx].val -= tu_params[idx].v_step;
        if (tu_params[idx].val < tu_params[idx].v_min)
            tu_params[idx].val = tu_params[idx].v_min;
    }
    else if (key_id == KEY_ID_K3) {
        tu_cursor++;
        uint8_t cur_page_end = tu_page * PARAMS_PER_PAGE + PARAMS_PER_PAGE;
        if (cur_page_end > tu_count) cur_page_end = tu_count;
        uint8_t cur_page_count = cur_page_end - tu_page * PARAMS_PER_PAGE;
        if (tu_cursor >= cur_page_count) {
            tu_cursor = 0;
            tu_page++;
            if (tu_page >= total_pages) tu_page = 0;
        }
    }
    else if (key_id == KEY_ID_K1) {
        tu_page++;
        if (tu_page >= total_pages) tu_page = 0;
        tu_cursor = 0;
    }
}
