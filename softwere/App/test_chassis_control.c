#include "test_chassis_control.h"

#include <stdio.h>
#include <string.h>

#include "attitude_estimator.h"
#include "buzzer.h"
#include "chassis_control.h"
#include "ds18b20.h"
#include "hcsr04.h"
#include "Key.h"
#include "ssd1306.h"
#include "stm32f1xx_hal.h"
#include "vofa_tuning.h"

#define CHASSIS_TEST_SPEED_STEP_CM_S 1.0f
#define CHASSIS_TEST_TARGET_MAX_CM_S 60.0f
#define CHASSIS_TEST_KEY_REPEAT_MS 180U
#define CHASSIS_TEST_SET_LONG_MS 1200U
#define CHASSIS_TEST_REFRESH_MS 300U
#define CHASSIS_TEST_SETUP_BLINK_MS 600U
#define CHASSIS_TEST_VOFA_MS 100U
#define CHASSIS_TEST_DISTANCE_MS 150U
#define CHASSIS_TEST_TEMP_MS 1000U
#define CHASSIS_TEST_DEFAULT_SPEED_CM_S 5.0f
#define CHASSIS_TEST_OBSTACLE_STOP_DEFAULT_CM 15.0f
#define CHASSIS_TEST_OBSTACLE_STOP_MIN_CM 8.0f
#define CHASSIS_TEST_OBSTACLE_STOP_MAX_CM 60.0f
#define CHASSIS_TEST_OBSTACLE_SLOW_RANGE_CM 30.0f
#define CHASSIS_TEST_OBSTACLE_MIN_CM_S 3.0f
#define CHASSIS_TEST_ACCEL_LIMIT_CM_S2 12.0f

typedef enum
{
    CHASSIS_TEST_UI_MENU = 0,
    CHASSIS_TEST_UI_RUN,
    CHASSIS_TEST_UI_SETUP_MENU,
    CHASSIS_TEST_UI_SETUP_SPEED,
    CHASSIS_TEST_UI_SETUP_STOP
} ChassisTestUiState_t;

static uint32_t s_last_refresh_tick;
static uint32_t s_last_vofa_tick;
static uint32_t s_last_distance_tick;
static uint32_t s_last_temp_tick;
static uint32_t s_last_key_repeat_tick;
static uint32_t s_last_target_ramp_tick;
static uint32_t s_set_down_tick;
static float s_requested_target_ticks_s;
static float s_limited_target_ticks_s;
static float s_command_target_ticks_s;
static float s_distance_cm;
static float s_temperature_c;
static float s_display_speed_cm_s;
static float s_stop_distance_cm;
static uint8_t s_obstacle_stop;
static uint8_t s_stop_latched;
static uint8_t s_temperature_valid;
static uint8_t s_oled_labels_drawn;
static uint8_t s_stop_screen_drawn;
static uint8_t s_set_long_handled;
static uint8_t s_menu_index;
static uint8_t s_setup_index;
static ChassisTestUiState_t s_ui_state;
static char s_oled_value_cache[4][17];
static char s_oled_cn_suffix_cache[4][9];
static uint16_t s_oled_cn_hash_cache[4];
static uint8_t s_oled_cn_count_cache[4];
static uint8_t s_oled_cn_selected_cache[4];
static uint8_t s_oled_cn_visible_cache[4];

static void ChassisControlTest_SendPidParams(void)
{
    float yaw_kp;
    float yaw_ki;
    float yaw_kd;
    float speed_kp;
    float speed_ki;
    float speed_kd;

    ChassisControl_GetPidParams(&yaw_kp, &yaw_ki, &yaw_kd,
                                &speed_kp, &speed_ki, &speed_kd);
    VofaTuning_PrintPidState(yaw_kp, yaw_ki, yaw_kd,
                             speed_kp, speed_ki, speed_kd);
}

static void ChassisControlTest_ProcessVofa(void)
{
    uint8_t index;
    float value;

    VofaTuning_Process();
    if (VofaTuning_TakePidUpdate(&index, &value) != 0U)
    {
        if (ChassisControl_SetPidParam(index, value) != 0U)
        {
            VofaTuning_PrintPidAck(index, value);
            ChassisControlTest_SendPidParams();
        }
    }
}

static void ChassisControlTest_SendTelemetry(void)
{
    ChassisControl_State_t chassis;
    AttitudeEuler_t euler;

    ChassisControl_GetState(&chassis);
    AttitudeEstimator_GetEuler(&euler);

    VofaTuning_PrintTelemetry(chassis.target_ticks_s,
                              chassis.target_cm_s,
                              s_requested_target_ticks_s,
                              ChassisControl_TicksToCmPerSecond(s_requested_target_ticks_s),
                              s_distance_cm,
                              chassis.speed_ticks_s,
                              chassis.speed_cm_s,
                              chassis.right_target_ticks_s,
                              chassis.left_target_ticks_s,
                              chassis.right_ticks_s,
                              chassis.left_ticks_s,
                              chassis.right_pwm,
                              chassis.left_pwm,
                              chassis.yaw_target_deg,
                              chassis.yaw_error_deg,
                              chassis.yaw_correction,
                              euler.roll_deg,
                              euler.pitch_deg,
                              euler.yaw_deg);
}

static int ChassisControlTest_FloatToInt(float value)
{
    if (value >= 0.0f)
    {
        return (int)(value + 0.5f);
    }

    return (int)(value - 0.5f);
}

static float ChassisControlTest_ClampFloat(float value, float min_value, float max_value)
{
    if (value > max_value)
    {
        return max_value;
    }
    if (value < min_value)
    {
        return min_value;
    }

    return value;
}

static void ChassisControlTest_ResetOledState(void)
{
    s_oled_labels_drawn = 0U;
    s_stop_screen_drawn = 0U;
    memset(s_oled_value_cache, 0, sizeof(s_oled_value_cache));
    memset(s_oled_cn_suffix_cache, 0, sizeof(s_oled_cn_suffix_cache));
    memset(s_oled_cn_hash_cache, 0, sizeof(s_oled_cn_hash_cache));
    memset(s_oled_cn_count_cache, 0, sizeof(s_oled_cn_count_cache));
    memset(s_oled_cn_selected_cache, 0, sizeof(s_oled_cn_selected_cache));
    memset(s_oled_cn_visible_cache, 0, sizeof(s_oled_cn_visible_cache));
    SSD1306_Clear();
}

static uint16_t ChassisControlTest_HashCN(const uint8_t *indices, uint8_t count)
{
    uint8_t i;
    uint16_t hash = 5381U;

    if (indices == 0)
    {
        return 0U;
    }

    for (i = 0U; i < count; i++)
    {
        hash = (uint16_t)((hash << 5U) + hash + indices[i]);
    }

    return hash;
}

static uint8_t ChassisControlTest_IsSetupBlinkOn(void)
{
    return (((HAL_GetTick() / CHASSIS_TEST_SETUP_BLINK_MS) & 1U) == 0U) ? 1U : 0U;
}

static void ChassisControlTest_WriteAsciiDirtyAt(uint8_t x,
                                                 uint8_t row,
                                                 char *cache,
                                                 uint8_t cache_size,
                                                 const char *value)
{
    char next[9];
    uint8_t col;
    char old_ch;
    char new_ch;
    uint8_t max_chars;

    if ((row >= 4U) || (cache == 0) || (cache_size == 0U) || (value == 0))
    {
        return;
    }

    memset(next, 0, sizeof(next));
    snprintf(next, sizeof(next), "%s", value);
    if (strcmp(cache, next) == 0)
    {
        return;
    }

    max_chars = (uint8_t)(cache_size - 1U);
    if (max_chars > 8U)
    {
        max_chars = 8U;
    }

    for (col = 0U; col < max_chars; col++)
    {
        old_ch = cache[col];
        new_ch = next[col];
        if (old_ch == new_ch)
        {
            if (new_ch == '\0')
            {
                break;
            }
            continue;
        }

        SSD1306_ClearArea16((uint8_t)(x + col * 8U), row, 8U);
        if (new_ch != '\0')
        {
            char one_char[2] = {new_ch, '\0'};
            SSD1306_WriteText16((uint8_t)(x + col * 8U), row, one_char);
        }

        if ((old_ch == '\0') && (new_ch == '\0'))
        {
            break;
        }
    }

    snprintf(cache, cache_size, "%s", next);
}

static void ChassisControlTest_WriteRow16(uint8_t row, const char *value)
{
    char next[17];
    uint8_t col;
    char old_ch;
    char new_ch;

    if ((row >= 4U) || (value == 0))
    {
        return;
    }

    if (s_oled_cn_count_cache[row] != 0U)
    {
        SSD1306_ClearRow16(row);
        s_oled_cn_hash_cache[row] = 0U;
        s_oled_cn_count_cache[row] = 0U;
        s_oled_cn_selected_cache[row] = 0U;
        memset(s_oled_cn_suffix_cache[row], 0, sizeof(s_oled_cn_suffix_cache[row]));
        memset(s_oled_value_cache[row], 0, sizeof(s_oled_value_cache[row]));
    }

    memset(next, 0, sizeof(next));
    snprintf(next, sizeof(next), "%s", value);
    if (strcmp(s_oled_value_cache[row], next) == 0)
    {
        return;
    }

    for (col = 0U; col < 16U; col++)
    {
        old_ch = s_oled_value_cache[row][col];
        new_ch = next[col];
        if (old_ch == new_ch)
        {
            if (new_ch == '\0')
            {
                break;
            }
            continue;
        }

        SSD1306_ClearArea16((uint8_t)(col * 8U), row, 8U);
        if (new_ch != '\0')
        {
            char one_char[2] = {new_ch, '\0'};
            SSD1306_WriteText16((uint8_t)(col * 8U), row, one_char);
        }

        if ((old_ch == '\0') && (new_ch == '\0'))
        {
            break;
        }
    }

    snprintf(s_oled_value_cache[row], sizeof(s_oled_value_cache[row]), "%s", next);
}

static void ChassisControlTest_WriteCNLine(uint8_t row,
                                           uint8_t selected,
                                           uint8_t visible,
                                           const uint8_t *indices,
                                           uint8_t count,
                                           const char *suffix)
{
    char suffix_next[9];
    uint16_t hash;
    uint8_t i;
    uint8_t x;
    uint8_t content_changed;

    if ((row >= 4U) || (indices == 0))
    {
        return;
    }

    memset(suffix_next, 0, sizeof(suffix_next));
    if (suffix != 0)
    {
        snprintf(suffix_next, sizeof(suffix_next), "%s", suffix);
    }

    hash = ChassisControlTest_HashCN(indices, count);
    content_changed = ((s_oled_cn_hash_cache[row] != hash) ||
                       (s_oled_cn_count_cache[row] != count)) ? 1U : 0U;

    if (visible == 0U)
    {
        if ((s_oled_cn_visible_cache[row] != 0U) ||
            (content_changed != 0U) ||
            (strcmp(s_oled_cn_suffix_cache[row], suffix_next) != 0))
        {
            SSD1306_ClearArea16(14U, row, 114U);
            SSD1306_ClearArea16(0U, row, 8U);
            if (selected != 0U)
            {
                SSD1306_WriteText16(0U, row, ">");
            }
        }
        s_oled_cn_hash_cache[row] = hash;
        s_oled_cn_count_cache[row] = count;
        s_oled_cn_selected_cache[row] = selected;
        snprintf(s_oled_cn_suffix_cache[row], sizeof(s_oled_cn_suffix_cache[row]), "%s", suffix_next);
        s_oled_cn_visible_cache[row] = 0U;
        memset(s_oled_value_cache[row], 0, sizeof(s_oled_value_cache[row]));
        return;
    }

    if (content_changed != 0U)
    {
        SSD1306_ClearRow16(row);
        s_oled_cn_hash_cache[row] = hash;
        s_oled_cn_count_cache[row] = count;
        s_oled_cn_selected_cache[row] = 0U;
        memset(s_oled_cn_suffix_cache[row], 0, sizeof(s_oled_cn_suffix_cache[row]));
        content_changed = 1U;
    }
    else if (s_oled_cn_visible_cache[row] == 0U)
    {
        SSD1306_ClearArea16(14U, row, 114U);
        memset(s_oled_cn_suffix_cache[row], 0, sizeof(s_oled_cn_suffix_cache[row]));
        content_changed = 1U;
    }

    if ((content_changed != 0U) ||
        (s_oled_cn_selected_cache[row] != selected))
    {
        SSD1306_ClearArea16(0U, row, 8U);
        if (selected != 0U)
        {
            SSD1306_WriteText16(0U, row, ">");
        }
        s_oled_cn_selected_cache[row] = selected;
    }
    s_oled_cn_visible_cache[row] = 1U;

    x = 14U;
    if (content_changed != 0U)
    {
        for (i = 0U; i < count; i++)
        {
            SSD1306_WriteCN12(x, row, indices[i]);
            x = (uint8_t)(x + 14U);
        }
    }

    ChassisControlTest_WriteAsciiDirtyAt((uint8_t)(14U + count * 14U + 2U),
                                         row,
                                         s_oled_cn_suffix_cache[row],
                                         (uint8_t)sizeof(s_oled_cn_suffix_cache[row]),
                                         suffix_next);
    memset(s_oled_value_cache[row], 0, sizeof(s_oled_value_cache[row]));
}

static void ChassisControlTest_WriteCNTitle(uint8_t row,
                                            const uint8_t *indices,
                                            uint8_t count)
{
    uint16_t hash;
    uint8_t i;
    uint8_t x;

    if ((row >= 4U) || (indices == 0) || (count == 0U))
    {
        return;
    }

    hash = ChassisControlTest_HashCN(indices, count);
    if ((s_oled_cn_hash_cache[row] == hash) &&
        (s_oled_cn_count_cache[row] == count))
    {
        return;
    }

    SSD1306_ClearRow16(row);
    s_oled_cn_hash_cache[row] = hash;
    s_oled_cn_count_cache[row] = count;
    s_oled_cn_selected_cache[row] = 0U;
    s_oled_cn_visible_cache[row] = 1U;
    memset(s_oled_cn_suffix_cache[row], 0, sizeof(s_oled_cn_suffix_cache[row]));
    memset(s_oled_value_cache[row], 0, sizeof(s_oled_value_cache[row]));

    x = (uint8_t)((128U - (uint16_t)count * 14U) / 2U);
    for (i = 0U; i < count; i++)
    {
        SSD1306_WriteCN12(x, row, indices[i]);
        x = (uint8_t)(x + 14U);
    }
}

static void ChassisControlTest_SetRequestedTarget(float target_ticks_s)
{
    s_requested_target_ticks_s = ChassisControlTest_ClampFloat(target_ticks_s,
                                                               0.0f,
                                                               ChassisControl_CmPerSecondToTicks(CHASSIS_TEST_TARGET_MAX_CM_S));
}

static void ChassisControlTest_AddRequestedTargetCm(float delta_cm_s)
{
    ChassisControlTest_SetRequestedTarget(s_requested_target_ticks_s +
                                          ChassisControl_CmPerSecondToTicks(delta_cm_s));
}

static void ChassisControlTest_AddStopDistance(float delta_cm)
{
    s_stop_distance_cm = ChassisControlTest_ClampFloat(s_stop_distance_cm + delta_cm,
                                                       CHASSIS_TEST_OBSTACLE_STOP_MIN_CM,
                                                       CHASSIS_TEST_OBSTACLE_STOP_MAX_CM);
}

static void ChassisControlTest_ProcessKeyRepeat(uint32_t now)
{
    if ((now - s_last_key_repeat_tick) < CHASSIS_TEST_KEY_REPEAT_MS)
    {
        return;
    }

    if (Key_IsDown(KEY_ID_UP) != 0U)
    {
        s_last_key_repeat_tick = now;
        ChassisControlTest_AddRequestedTargetCm(CHASSIS_TEST_SPEED_STEP_CM_S);
    }
    else if (Key_IsDown(KEY_ID_DOWN) != 0U)
    {
        s_last_key_repeat_tick = now;
        ChassisControlTest_AddRequestedTargetCm(-CHASSIS_TEST_SPEED_STEP_CM_S);
    }
}

static KeyId_t ChassisControlTest_GetRepeatKey(uint32_t now)
{
    if ((now - s_last_key_repeat_tick) < CHASSIS_TEST_KEY_REPEAT_MS)
    {
        return KEY_ID_NONE;
    }

    if (Key_IsDown(KEY_ID_UP) != 0U)
    {
        s_last_key_repeat_tick = now;
        return KEY_ID_UP;
    }

    if (Key_IsDown(KEY_ID_DOWN) != 0U)
    {
        s_last_key_repeat_tick = now;
        return KEY_ID_DOWN;
    }

    return KEY_ID_NONE;
}

static uint8_t ChassisControlTest_ProcessSetLongPress(uint32_t now)
{
    if (s_ui_state != CHASSIS_TEST_UI_RUN)
    {
        if (Key_IsDown(KEY_ID_SET) == 0U)
        {
            s_set_down_tick = 0U;
            s_set_long_handled = 0U;
        }
        return 0U;
    }

    if (Key_IsDown(KEY_ID_SET) != 0U)
    {
        if (s_set_down_tick == 0U)
        {
            s_set_down_tick = now;
        }
        else if ((s_set_long_handled == 0U) &&
                 ((now - s_set_down_tick) >= CHASSIS_TEST_SET_LONG_MS))
        {
            AttitudeEuler_t euler;

            s_set_long_handled = 1U;
            s_stop_latched = 0U;
            s_obstacle_stop = 0U;
            s_requested_target_ticks_s = 0.0f;
            s_limited_target_ticks_s = 0.0f;
            s_command_target_ticks_s = 0.0f;
            s_last_target_ramp_tick = now;
            s_display_speed_cm_s = 0.0f;
            s_ui_state = CHASSIS_TEST_UI_MENU;
            s_menu_index = 0U;
            ChassisControlTest_ResetOledState();
            Buzzer_Off();

            AttitudeEstimator_GetEuler(&euler);
            ChassisControl_SetEnabled(0U, euler.yaw_deg);
            ChassisControl_SetTargetTicksPerSecond(0.0f);
            return 1U;
        }
    }
    else
    {
        s_set_down_tick = 0U;
        s_set_long_handled = 0U;
    }

    return 0U;
}

static void ChassisControlTest_UpdateDistance(uint32_t now)
{
    float distance;

    if ((now - s_last_distance_tick) < CHASSIS_TEST_DISTANCE_MS)
    {
        return;
    }

    s_last_distance_tick = now;
    distance = HCSR04_ReadDistance();
    if (distance > 0.0f)
    {
        s_distance_cm = distance;
    }
}

static void ChassisControlTest_UpdateTemperature(uint32_t now)
{
    float temperature;

    if ((now - s_last_temp_tick) < CHASSIS_TEST_TEMP_MS)
    {
        return;
    }

    s_last_temp_tick = now;
    if (DS18B20_ReadTemperature(&temperature) != 0U)
    {
        s_temperature_c = temperature;
        s_temperature_valid = 1U;
    }
    (void)DS18B20_StartConversion();
}

static float ChassisControlTest_GetObstacleLimitedTarget(void)
{
    float scale;
    float limited_target;
    float min_target;
    float slow_distance_cm;

    s_obstacle_stop = 0U;
    if (s_stop_latched != 0U)
    {
        s_obstacle_stop = 1U;
        return 0.0f;
    }

    if ((ChassisControl_IsEnabled() == 0U) ||
        (s_requested_target_ticks_s <= 0.0f) ||
        (s_distance_cm <= 0.0f))
    {
        return s_requested_target_ticks_s;
    }

    if (s_distance_cm <= s_stop_distance_cm)
    {
        s_obstacle_stop = 1U;
        s_stop_latched = 1U;
        return 0.0f;
    }

    slow_distance_cm = s_stop_distance_cm + CHASSIS_TEST_OBSTACLE_SLOW_RANGE_CM;
    if (s_distance_cm >= slow_distance_cm)
    {
        return s_requested_target_ticks_s;
    }

    scale = (s_distance_cm - s_stop_distance_cm) /
            (slow_distance_cm - s_stop_distance_cm);

    limited_target = s_requested_target_ticks_s *
                     ChassisControlTest_ClampFloat(scale, 0.0f, 1.0f);
    min_target = ChassisControl_CmPerSecondToTicks(CHASSIS_TEST_OBSTACLE_MIN_CM_S);
    if (min_target > s_requested_target_ticks_s)
    {
        min_target = s_requested_target_ticks_s;
    }
    if (limited_target < min_target)
    {
        limited_target = min_target;
    }

    return limited_target;
}

static float ChassisControlTest_UpdateCommandTarget(uint32_t now, float target_ticks_s)
{
    uint32_t elapsed;
    float step_ticks_s;

    if ((ChassisControl_IsEnabled() == 0U) ||
        (s_stop_latched != 0U) ||
        (target_ticks_s <= 0.0f))
    {
        s_command_target_ticks_s = 0.0f;
        s_last_target_ramp_tick = now;
        return 0.0f;
    }

    if (s_last_target_ramp_tick == 0U)
    {
        s_last_target_ramp_tick = now;
    }

    elapsed = now - s_last_target_ramp_tick;
    s_last_target_ramp_tick = now;
    step_ticks_s = ChassisControl_CmPerSecondToTicks(CHASSIS_TEST_ACCEL_LIMIT_CM_S2) *
                   ((float)elapsed * 0.001f);

    if (s_command_target_ticks_s < target_ticks_s)
    {
        s_command_target_ticks_s += step_ticks_s;
        if (s_command_target_ticks_s > target_ticks_s)
        {
            s_command_target_ticks_s = target_ticks_s;
        }
    }
    else
    {
        s_command_target_ticks_s = target_ticks_s;
    }

    return s_command_target_ticks_s;
}

static void ChassisControlTest_WriteCNLabel3(uint8_t row,
                                             uint8_t first,
                                             uint8_t second,
                                             uint8_t third)
{
    SSD1306_WriteCN12(0U, row, first);
    SSD1306_WriteCN12(14U, row, second);
    SSD1306_WriteCN12(28U, row, third);
}

static void ChassisControlTest_WriteCNLabel2(uint8_t row, uint8_t first, uint8_t second)
{
    SSD1306_WriteCN12(0U, row, first);
    SSD1306_WriteCN12(14U, row, second);
}

static void ChassisControlTest_DrawLabels(void)
{
    uint8_t row;

    if (s_oled_labels_drawn != 0U)
    {
        return;
    }

    for (row = 0U; row < 4U; row++)
    {
        SSD1306_ClearRow16(row);
        memset(s_oled_value_cache[row], 0, sizeof(s_oled_value_cache[row]));
    }

    ChassisControlTest_WriteCNLabel3(0U, SSD1306_CN_MU, SSD1306_CN_BIAO, SSD1306_CN_SU);
    ChassisControlTest_WriteCNLabel3(1U, SSD1306_CN_SHI, SSD1306_CN_JI, SSD1306_CN_SU);
    ChassisControlTest_WriteCNLabel2(2U, SSD1306_CN_JU, SSD1306_CN_LI);
    ChassisControlTest_WriteCNLabel2(3U, SSD1306_CN_WEN, SSD1306_CN_DU);
    s_oled_labels_drawn = 1U;
}

static void ChassisControlTest_DrawStopped(void)
{
    if (s_stop_screen_drawn != 0U)
    {
        return;
    }

    SSD1306_Clear();
    SSD1306_WriteCN12(43U, 1U, SSD1306_CN_YI);
    SSD1306_WriteCN12(58U, 1U, SSD1306_CN_TING);
    SSD1306_WriteCN12(73U, 1U, SSD1306_CN_ZHI);
    s_stop_screen_drawn = 1U;
    s_oled_labels_drawn = 0U;
    memset(s_oled_value_cache, 0, sizeof(s_oled_value_cache));
}

static void ChassisControlTest_WriteValue16(uint8_t row, const char *value)
{
    char next[17];
    uint8_t col;
    char old_ch;
    char new_ch;

    if ((row >= 4U) || (value == 0))
    {
        return;
    }

    memset(next, 0, sizeof(next));
    snprintf(next, sizeof(next), "%s", value);
    if (strcmp(s_oled_value_cache[row], next) == 0)
    {
        return;
    }

    for (col = 0U; col < 16U; col++)
    {
        old_ch = s_oled_value_cache[row][col];
        new_ch = next[col];
        if (old_ch == new_ch)
        {
            if (new_ch == '\0')
            {
                break;
            }
            continue;
        }

        SSD1306_ClearArea16((uint8_t)(46U + col * 8U), row, 8U);
        if (new_ch != '\0')
        {
            char one_char[2] = {new_ch, '\0'};
            SSD1306_WriteText16((uint8_t)(46U + col * 8U), row, one_char);
        }

        if ((old_ch == '\0') && (new_ch == '\0'))
        {
            break;
        }
    }

    snprintf(s_oled_value_cache[row], sizeof(s_oled_value_cache[row]), "%s", next);
}

static void ChassisControlTest_DrawMenu(void)
{
    static const uint8_t title[] = {
        SSD1306_CN_XUAN, SSD1306_CN_ZE, SSD1306_CN_MO, SSD1306_CN_SHI2
    };
    static const uint8_t one_key_start[] = {
        SSD1306_CN_YI2, SSD1306_CN_JIAN, SSD1306_CN_QI, SSD1306_CN_DONG
    };
    static const uint8_t setting[] = {
        SSD1306_CN_SHE, SSD1306_CN_ZHI2
    };
    ChassisControlTest_WriteCNTitle(0U, title, (uint8_t)(sizeof(title) / sizeof(title[0])));
    ChassisControlTest_WriteCNLine(1U, (s_menu_index == 0U) ? 1U : 0U,
                                   1U,
                                   one_key_start,
                                   (uint8_t)(sizeof(one_key_start) / sizeof(one_key_start[0])),
                                   0);
    ChassisControlTest_WriteCNLine(2U, (s_menu_index == 1U) ? 1U : 0U,
                                   1U,
                                   setting,
                                   (uint8_t)(sizeof(setting) / sizeof(setting[0])),
                                   0);
    ChassisControlTest_WriteRow16(3U, "");
}

static void ChassisControlTest_DrawSetup(void)
{
    static const uint8_t title[] = {
        SSD1306_CN_SHE, SSD1306_CN_ZHI2
    };
    static const uint8_t target_speed[] = {
        SSD1306_CN_MU, SSD1306_CN_BIAO, SSD1306_CN_SU, SSD1306_CN_DU
    };
    static const uint8_t ultrasonic_distance[] = {
        SSD1306_CN_CHAO, SSD1306_CN_SHENG, SSD1306_CN_BO,
        SSD1306_CN_JU2, SSD1306_CN_LI2
    };
    static const uint8_t back[] = {
        SSD1306_CN_FAN, SSD1306_CN_HUI
    };
    char line[17];
    uint8_t blink_on;
    uint8_t speed_selected;
    uint8_t stop_selected;
    uint8_t back_selected;

    ChassisControlTest_WriteCNTitle(0U, title, (uint8_t)(sizeof(title) / sizeof(title[0])));
    blink_on = ChassisControlTest_IsSetupBlinkOn();
    speed_selected = ((s_setup_index == 0U) ||
                      (s_ui_state == CHASSIS_TEST_UI_SETUP_SPEED)) ? 1U : 0U;
    stop_selected = ((s_setup_index == 1U) ||
                     (s_ui_state == CHASSIS_TEST_UI_SETUP_STOP)) ? 1U : 0U;
    back_selected = (s_setup_index == 2U) ? 1U : 0U;

    snprintf(line, sizeof(line), "%02d",
             ChassisControlTest_FloatToInt(ChassisControl_TicksToCmPerSecond(s_requested_target_ticks_s)));
    ChassisControlTest_WriteCNLine(1U, speed_selected,
                                   ((s_ui_state == CHASSIS_TEST_UI_SETUP_MENU) &&
                                    (s_setup_index == 0U)) ? blink_on : 1U,
                                   target_speed,
                                   (uint8_t)(sizeof(target_speed) / sizeof(target_speed[0])),
                                   line);

    snprintf(line, sizeof(line), "%02d",
             ChassisControlTest_FloatToInt(s_stop_distance_cm));
    ChassisControlTest_WriteCNLine(2U, stop_selected,
                                   ((s_ui_state == CHASSIS_TEST_UI_SETUP_MENU) &&
                                    (s_setup_index == 1U)) ? blink_on : 1U,
                                   ultrasonic_distance,
                                   (uint8_t)(sizeof(ultrasonic_distance) / sizeof(ultrasonic_distance[0])),
                                   line);
    ChassisControlTest_WriteCNLine(3U, back_selected,
                                   ((s_ui_state == CHASSIS_TEST_UI_SETUP_MENU) &&
                                    (s_setup_index == 2U)) ? blink_on : 1U,
                                   back,
                                   (uint8_t)(sizeof(back) / sizeof(back[0])),
                                   0);
}

static void ChassisControlTest_StartRun(uint32_t now)
{
    AttitudeEuler_t euler;

    s_ui_state = CHASSIS_TEST_UI_RUN;
    s_stop_latched = 0U;
    s_obstacle_stop = 0U;
    s_command_target_ticks_s = 0.0f;
    s_last_target_ramp_tick = now;
    s_display_speed_cm_s = 0.0f;
    Buzzer_Off();
    ChassisControlTest_ResetOledState();

    AttitudeEstimator_GetEuler(&euler);
    AttitudeEstimator_ResetYaw();
    AttitudeEstimator_GetEuler(&euler);
    ChassisControl_SetEnabled(1U, euler.yaw_deg);
}

static void ChassisControlTest_ProcessMenuKey(uint32_t now, KeyId_t key)
{
    if ((key == KEY_ID_UP) || (key == KEY_ID_DOWN))
    {
        s_last_key_repeat_tick = now;
        s_menu_index = (s_menu_index == 0U) ? 1U : 0U;
    }
    else if (key == KEY_ID_SET)
    {
        if (s_menu_index == 0U)
        {
            ChassisControlTest_StartRun(now);
        }
        else
        {
            s_ui_state = CHASSIS_TEST_UI_SETUP_MENU;
            s_setup_index = 0U;
        }
    }
}

static void ChassisControlTest_ProcessSetupKey(uint32_t now, KeyId_t key)
{
    if (s_ui_state == CHASSIS_TEST_UI_SETUP_MENU)
    {
        if (key == KEY_ID_UP)
        {
            s_last_key_repeat_tick = now;
            s_setup_index = (s_setup_index == 0U) ? 2U : (uint8_t)(s_setup_index - 1U);
        }
        else if (key == KEY_ID_DOWN)
        {
            s_last_key_repeat_tick = now;
            s_setup_index = (uint8_t)((s_setup_index + 1U) % 3U);
        }
        else if (key == KEY_ID_SET)
        {
            if (s_setup_index == 0U)
            {
                s_ui_state = CHASSIS_TEST_UI_SETUP_SPEED;
            }
            else if (s_setup_index == 1U)
            {
                s_ui_state = CHASSIS_TEST_UI_SETUP_STOP;
            }
            else
            {
                s_ui_state = CHASSIS_TEST_UI_MENU;
                s_menu_index = 0U;
            }
        }
        return;
    }

    if (key == KEY_ID_UP)
    {
        s_last_key_repeat_tick = now;
        if (s_ui_state == CHASSIS_TEST_UI_SETUP_SPEED)
        {
            ChassisControlTest_AddRequestedTargetCm(CHASSIS_TEST_SPEED_STEP_CM_S);
        }
        else
        {
            ChassisControlTest_AddStopDistance(1.0f);
        }
    }
    else if (key == KEY_ID_DOWN)
    {
        s_last_key_repeat_tick = now;
        if (s_ui_state == CHASSIS_TEST_UI_SETUP_SPEED)
        {
            ChassisControlTest_AddRequestedTargetCm(-CHASSIS_TEST_SPEED_STEP_CM_S);
        }
        else
        {
            ChassisControlTest_AddStopDistance(-1.0f);
        }
    }
    else if (key == KEY_ID_SET)
    {
        if (s_ui_state == CHASSIS_TEST_UI_SETUP_SPEED)
        {
            s_ui_state = CHASSIS_TEST_UI_SETUP_MENU;
            s_setup_index = 0U;
        }
        else
        {
            s_ui_state = CHASSIS_TEST_UI_SETUP_MENU;
            s_setup_index = 1U;
        }
    }
}

static void ChassisControlTest_Draw(void)
{
    char line[17];
    ChassisControl_State_t chassis;
    float target_cm_s;
    float shown_speed;

    if (s_ui_state == CHASSIS_TEST_UI_MENU)
    {
        ChassisControlTest_DrawMenu();
        return;
    }

    if ((s_ui_state == CHASSIS_TEST_UI_SETUP_MENU) ||
        (s_ui_state == CHASSIS_TEST_UI_SETUP_SPEED) ||
        (s_ui_state == CHASSIS_TEST_UI_SETUP_STOP))
    {
        ChassisControlTest_DrawSetup();
        return;
    }

    ChassisControl_GetState(&chassis);

    if (s_stop_latched != 0U)
    {
        ChassisControlTest_DrawStopped();
        return;
    }

    ChassisControlTest_DrawLabels();

    target_cm_s = ChassisControl_TicksToCmPerSecond(s_requested_target_ticks_s);
    snprintf(line, sizeof(line), "%04.1fcm/s", target_cm_s);
    ChassisControlTest_WriteValue16(0U, line);

    shown_speed = chassis.speed_cm_s;
    if ((chassis.enabled != 0U) &&
        (chassis.target_cm_s > 0.0f) &&
        (shown_speed < 0.05f) &&
        (s_display_speed_cm_s > 0.2f))
    {
        shown_speed = s_display_speed_cm_s * 0.85f;
    }
    s_display_speed_cm_s += (shown_speed - s_display_speed_cm_s) * 0.50f;
    if ((chassis.enabled == 0U) && (chassis.target_cm_s <= 0.0f))
    {
        s_display_speed_cm_s *= 0.80f;
        if (s_display_speed_cm_s < 0.05f)
        {
            s_display_speed_cm_s = 0.0f;
        }
    }

    snprintf(line, sizeof(line), "%04.1fcm/s", s_display_speed_cm_s);
    ChassisControlTest_WriteValue16(1U, line);

    snprintf(line, sizeof(line), "%03dcm",
             ChassisControlTest_FloatToInt(s_distance_cm));
    ChassisControlTest_WriteValue16(2U, line);

    if (s_temperature_valid != 0U)
    {
        snprintf(line, sizeof(line), "%4.1fC", s_temperature_c);
    }
    else
    {
        snprintf(line, sizeof(line), "--.-C");
    }
    ChassisControlTest_WriteValue16(3U, line);
}

void ChassisControlTest_Init(void)
{
    s_last_refresh_tick = 0U;
    s_last_vofa_tick = 0U;
    s_last_distance_tick = 0U;
    s_last_temp_tick = 0U;
    s_last_key_repeat_tick = 0U;
    s_last_target_ramp_tick = 0U;
    s_set_down_tick = 0U;
    s_requested_target_ticks_s = ChassisControl_CmPerSecondToTicks(CHASSIS_TEST_DEFAULT_SPEED_CM_S);
    s_limited_target_ticks_s = 0.0f;
    s_command_target_ticks_s = 0.0f;
    s_distance_cm = 0.0f;
    s_temperature_c = 0.0f;
    s_display_speed_cm_s = 0.0f;
    s_stop_distance_cm = CHASSIS_TEST_OBSTACLE_STOP_DEFAULT_CM;
    s_obstacle_stop = 0U;
    s_stop_latched = 0U;
    s_temperature_valid = 0U;
    s_oled_labels_drawn = 0U;
    s_stop_screen_drawn = 0U;
    s_set_long_handled = 0U;
    s_menu_index = 0U;
    s_setup_index = 0U;
    s_ui_state = CHASSIS_TEST_UI_MENU;
    memset(s_oled_value_cache, 0, sizeof(s_oled_value_cache));

    Key_Init();
    HCSR04_Init();
    DS18B20_Init();
    (void)DS18B20_StartConversion();
    Buzzer_Init();
    AttitudeEstimator_Init();
    ChassisControl_Init();
    VofaTuning_Init();

    SSD1306_Init();
    SSD1306_Clear();
    ChassisControlTest_Draw();
    ChassisControlTest_SendPidParams();
}

void ChassisControlTest_Update(void)
{
    uint32_t now = HAL_GetTick();
    KeyId_t key;
    AttitudeEuler_t euler;

    Key_Update();
    key = Key_GetPressed();
    ChassisControlTest_ProcessVofa();

    if (s_ui_state == CHASSIS_TEST_UI_MENU)
    {
        ChassisControlTest_ProcessMenuKey(now, key);
        ChassisControlTest_ProcessMenuKey(now, ChassisControlTest_GetRepeatKey(now));
        AttitudeEstimator_Update();
        ChassisControlTest_UpdateDistance(now);
        ChassisControlTest_UpdateTemperature(now);
        Buzzer_Update();

        if ((now - s_last_refresh_tick) >= CHASSIS_TEST_REFRESH_MS)
        {
            s_last_refresh_tick = now;
            ChassisControlTest_Draw();
        }
        return;
    }

    if ((s_ui_state == CHASSIS_TEST_UI_SETUP_MENU) ||
        (s_ui_state == CHASSIS_TEST_UI_SETUP_SPEED) ||
        (s_ui_state == CHASSIS_TEST_UI_SETUP_STOP))
    {
        ChassisControlTest_ProcessSetupKey(now, key);
        ChassisControlTest_ProcessSetupKey(now, ChassisControlTest_GetRepeatKey(now));
        ChassisControl_SetTargetTicksPerSecond(0.0f);
        AttitudeEstimator_Update();
        ChassisControlTest_UpdateDistance(now);
        ChassisControlTest_UpdateTemperature(now);
        Buzzer_Update();

        if ((now - s_last_refresh_tick) >= CHASSIS_TEST_REFRESH_MS)
        {
            s_last_refresh_tick = now;
            ChassisControlTest_Draw();
        }
        return;
    }

    if (ChassisControlTest_ProcessSetLongPress(now) != 0U)
    {
        key = KEY_ID_NONE;
    }

    if ((key == KEY_ID_SET) && (s_set_long_handled == 0U) && (s_stop_latched == 0U))
    {
        AttitudeEstimator_GetEuler(&euler);
        if (ChassisControl_IsEnabled() == 0U)
        {
            AttitudeEstimator_ResetYaw();
            AttitudeEstimator_GetEuler(&euler);
            ChassisControl_SetEnabled(1U, euler.yaw_deg);
            s_command_target_ticks_s = 0.0f;
            s_last_target_ramp_tick = now;
        }
        else
        {
            ChassisControl_SetEnabled(0U, euler.yaw_deg);
            s_command_target_ticks_s = 0.0f;
            s_last_target_ramp_tick = now;
            Buzzer_Off();
        }
    }
    else if (key == KEY_ID_UP)
    {
        s_last_key_repeat_tick = now;
        if (s_stop_latched == 0U)
        {
            ChassisControlTest_AddRequestedTargetCm(CHASSIS_TEST_SPEED_STEP_CM_S);
        }
    }
    else if (key == KEY_ID_DOWN)
    {
        s_last_key_repeat_tick = now;
        if (s_stop_latched == 0U)
        {
            ChassisControlTest_AddRequestedTargetCm(-CHASSIS_TEST_SPEED_STEP_CM_S);
        }
    }
    else if (s_stop_latched == 0U)
    {
        ChassisControlTest_ProcessKeyRepeat(now);
    }

    s_limited_target_ticks_s = ChassisControlTest_GetObstacleLimitedTarget();
    ChassisControl_SetTargetTicksPerSecond(
        ChassisControlTest_UpdateCommandTarget(now, s_limited_target_ticks_s));

    AttitudeEstimator_Update();
    AttitudeEstimator_GetEuler(&euler);
    ChassisControl_Update(euler.yaw_deg);
    ChassisControlTest_UpdateDistance(now);
    ChassisControlTest_UpdateTemperature(now);
    Key_Update();
    Buzzer_Update();

    if ((s_stop_latched != 0U) ||
        ((ChassisControl_IsEnabled() != 0U) &&
         (s_obstacle_stop != 0U) &&
         (s_requested_target_ticks_s > 0.0f)))
    {
        Buzzer_On();
    }
    else if (s_obstacle_stop == 0U)
    {
        Buzzer_Off();
    }
    else if (ChassisControl_IsEnabled() == 0U)
    {
        Buzzer_Off();
    }

    if ((now - s_last_refresh_tick) >= CHASSIS_TEST_REFRESH_MS)
    {
        s_last_refresh_tick = now;
        ChassisControlTest_Draw();
    }

    if ((now - s_last_vofa_tick) >= CHASSIS_TEST_VOFA_MS)
    {
        s_last_vofa_tick = now;
        ChassisControlTest_SendTelemetry();
    }
}
