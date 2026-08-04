/**
 * @file    servo_smooth.c
 * @brief   舵机平滑控制实现
 *          - 指数平滑模式 (#AVR)  速度连续，无停顿，响应快
 *          - 五次多项式模式 (#A)  保留兼容
 *          - 更新周期 20ms，错峰启动
 */

#include "servo_smooth.h"
#include "pwm.h"
#include <string.h>
#include <stdbool.h>
#include <stdlib.h>
/* ---------- 全局变量 ---------- */
uint32_t add = 0;   /**< 中断计数器 */

/* ---------- 舵机硬件映射表（含输入范围、偏移、反转） ---------- */
typedef struct {
    PWMX *htim;              /**< 定时器句柄 */
    servo_x channel;         /**< 通道 */
    servo_type_t type;       /**< 舵机物理类型：servo_270 或 servo_180 */
    float input_min;         /**< 用户输入角度下限 */
    float input_max;         /**< 用户输入角度上限 */
    float offset_deg;        /**< 偏差：物理角度 = (用户角度 - offset) * (reverse?-1:1) */
    bool reverse;            /**< 是否反转 */
} ServoMap;

static const ServoMap s_servo_map[SMOOTH_SERVO_NUM] = {
    {&PWM1, servo_1, servo_270, -135.0f, 135.0f, 0.0f, true},
    {&PWM1, servo_2, servo_270, -90.0f, 90.0f, -4.5f, true},
    {&PWM1, servo_3, servo_270, -133.5f, 136.5f, -2.5f, false},
    {&PWM2, servo_1, servo_270, -90.0f, 180.0f, 45.0f, false},
    {&PWM2, servo_2, servo_180, -90.0f, 90.0f, 0.0f, false},
    {&PWM2, servo_3, servo_180, -90.0f, 90.0f, 0.0f, false}
};

/* ---------- 错峰参数 ---------- */
#define PEAK_SPREAD_MS  5

/* ---------- 0.1° 微步增量表 ---------- */
static const uint16_t interp_delta_270[10] = {0,1,1,2,3,4,4,5,6,7};
static const uint16_t interp_delta_180[10] = {0,1,2,3,4,6,7,8,9,10};

/* ---------- 初始角度参数（用户角度） ---------- */
static const int16_t servo_init_angle[SMOOTH_SERVO_NUM] = {0, -45, 90, 0, 0, 0};

/* ---------- 五次多项式运动控制块（保留） ---------- */
typedef struct {
    uint8_t state;                  /**< 0:空闲,1:延迟,2:运动 */
    int32_t start_angle_x10;        /**< 起始物理角度（0.1°） */
    int32_t target_angle_x10;       /**< 目标物理角度 */
    uint16_t duration_ms;
    uint16_t delay_ms;
    uint32_t delay_elapsed;
    uint32_t elapsed_ms;
    uint32_t move_duration;
    int32_t current_angle_x10;      /**< 当前物理角度（0.1°） */
} SmoothMotion;

static SmoothMotion s_motion[SMOOTH_SERVO_NUM];

/* ---------- 指数平滑跟踪控制块（替代线性插值） ---------- */
typedef struct {
    int32_t target_angle_x10;       /**< 上位机下发的目标物理角度（0.1°） */
    uint8_t  mode;                  /**< 0=空闲, 1=指数平滑跟踪 */
} ExponentialTrack;

static ExponentialTrack s_track[SMOOTH_SERVO_NUM];

/** @brief 指数平滑时间常数（毫秒），值越小响应越快但可能不平滑 */
#define EXPO_TIME_CONSTANT_MS   60

/* ---------- 内部辅助函数 ---------- */
static int32_t clamp_physical_angle_x10(int32_t angle_x10, servo_type_t type);
static void output_servo_angle_x10(uint8_t index, int32_t angle_x10);
static uint16_t quintic_ease(uint16_t t);

/* ========== 公共 API ========== */

/**
 * @brief  初始化舵机控制，设置初始角度并开启 PWM
 */
void smooth_servo_init(void) {
    memset(s_motion, 0, sizeof(s_motion));
    memset(s_track, 0, sizeof(s_track));   // 初始化指数平滑结构体

    for (int i = 0; i < SMOOTH_SERVO_NUM; i++) {
        const ServoMap *map = &s_servo_map[i];

        // 用户初始角度
        float user = (float)servo_init_angle[i];
        if (user < map->input_min) user = map->input_min;
        if (user > map->input_max) user = map->input_max;

        // 转换为物理角度
        float physical = user - map->offset_deg;
        if (map->reverse) physical = -physical;
        if (map->type == servo_270) {
            if (physical < -135.0f) physical = -135.0f;
            if (physical > 135.0f) physical = 135.0f;
        } else {
            if (physical < -90.0f) physical = -90.0f;
            if (physical > 90.0f) physical = 90.0f;
        }

        int32_t init_angle_x10 = (int32_t)(physical * 10.0f + (physical >= 0 ? 0.5f : -0.5f));
        s_motion[i].current_angle_x10 = init_angle_x10;

        // 立即输出 PWM
        output_servo_angle_x10(i, init_angle_x10);
    }
}

/**
 * @brief  设置绝对角度（五次多项式，兼容旧指令 #A）
 */
void smooth_servo_set_angle(uint8_t index, float angle, uint16_t duration_ms) {
    if (index >= SMOOTH_SERVO_NUM) return;
    if (duration_ms == 0) duration_ms = 1;

    const ServoMap *map = &s_servo_map[index];
    float user = angle;
    if (user < map->input_min) user = map->input_min;
    if (user > map->input_max) user = map->input_max;
    float physical = user - map->offset_deg;
    if (map->reverse) physical = -physical;
    if (map->type == servo_270) {
        if (physical < -135.0f) physical = -135.0f;
        if (physical > 135.0f) physical = 135.0f;
    } else {
        if (physical < -90.0f) physical = -90.0f;
        if (physical > 90.0f) physical = 90.0f;
    }
    int32_t target_x10 = (int32_t)(physical * 10.0f + 0.5f);

    uint16_t delay = index * PEAK_SPREAD_MS;
    if (delay >= duration_ms) delay = duration_ms - 1;

    s_motion[index].start_angle_x10 = s_motion[index].current_angle_x10;
    s_motion[index].target_angle_x10 = target_x10;
    s_motion[index].duration_ms = duration_ms;
    s_motion[index].delay_ms = delay;
    s_motion[index].delay_elapsed = 0;
    s_motion[index].elapsed_ms = 0;
    s_motion[index].move_duration = duration_ms - delay;
    s_motion[index].state = (delay > 0) ? 1 : 2;

    // 禁用指数平滑模式，避免冲突
    s_track[index].mode = 0;
}

/**
 * @brief  设置绝对角度（指数平滑模式，用于 #AVR 指令）
 * @note   duration_ms 参数保留但不使用；平滑速度由 EXPO_TIME_CONSTANT_MS 控制
 */
void smooth_servo_set_angle_linear(uint8_t index, float angle, uint16_t duration_ms) {
    if (index >= SMOOTH_SERVO_NUM) return;
    (void)duration_ms;   // 不使用运动时长

    const ServoMap *map = &s_servo_map[index];
    float user = angle;
    if (user < map->input_min) user = map->input_min;
    if (user > map->input_max) user = map->input_max;
    float physical = user - map->offset_deg;
    if (map->reverse) physical = -physical;
    if (map->type == servo_270) {
        if (physical < -135.0f) physical = -135.0f;
        if (physical > 135.0f) physical = 135.0f;
    } else {
        if (physical < -90.0f) physical = -90.0f;
        if (physical > 90.0f) physical = 90.0f;
    }

    int32_t target_x10 = (int32_t)(physical * 10.0f + 0.5f);
    s_track[index].target_angle_x10 = target_x10;
    s_track[index].mode = 1;

    // 禁用五次多项式运动，避免冲突
    s_motion[index].state = 0;
}

void smooth_servo_stop(uint8_t index) {
    if (index < SMOOTH_SERVO_NUM) {
        s_motion[index].state = 0;
        s_track[index].mode = 0;
    }
}

uint8_t smooth_servo_is_moving(uint8_t index) {
    if (index >= SMOOTH_SERVO_NUM) return 0;
    return (s_motion[index].state != 0) || (s_track[index].mode != 0);
}

int smooth_servo_get_current_angle(uint8_t index) {
    if (index >= SMOOTH_SERVO_NUM) return 0;
    int32_t val = s_motion[index].current_angle_x10;
    if (val >= 0) return (int)((val + 5) / 10);
    else return (int)((val - 5) / 10);
}

/**
 * @brief  获取用户角度（从当前物理角度反算）
 */
int smooth_servo_get_user_angle(uint8_t index) {
    if (index >= SMOOTH_SERVO_NUM) return 0;
    int32_t phys_x10 = s_motion[index].current_angle_x10;
    float physical = phys_x10 / 10.0f;
    const ServoMap *map = &s_servo_map[index];
    if (map->reverse) physical = -physical;
    float user = physical + map->offset_deg;
    return (int)(user + (user >= 0 ? 0.5f : -0.5f));
}

/* ========== 更新核心 ========== */

/**
 * @brief  20ms 定时更新：优先处理指数平滑跟踪，再处理五次多项式
 */
void smooth_servo_update(void) {
    // ---- 指数平滑跟踪模式 ----
    for (uint8_t i = 0; i < SMOOTH_SERVO_NUM; i++) {
        if (s_track[i].mode == 0) continue;

        int32_t current = s_motion[i].current_angle_x10;
        int32_t target  = s_track[i].target_angle_x10;
        int32_t error   = target - current;

        // 当误差足够小（<=0.1°）时，直接到位并退出跟踪模式
        if (abs(error) <= 1) {
            current = target;
            s_track[i].mode = 0;
        } else {
            // 指数平滑：每 20ms 移动剩余误差的 (20 / EXPO_TIME_CONSTANT_MS)
            int32_t step = error * 20 / EXPO_TIME_CONSTANT_MS;
            if (step == 0) step = (error > 0) ? 1 : -1;   // 确保至少移动一步
            current += step;
        }

        // 物理限幅并输出
        servo_type_t type = s_servo_map[i].type;
        current = clamp_physical_angle_x10(current, type);
        s_motion[i].current_angle_x10 = current;
        output_servo_angle_x10(i, current);
    }

    // ---- 五次多项式模式 ----
    for (uint8_t i = 0; i < SMOOTH_SERVO_NUM; i++) {
        if (s_motion[i].state == 0) continue;

        if (s_motion[i].state == 1) {  // 延迟阶段
            s_motion[i].delay_elapsed += 20;
            if (s_motion[i].delay_elapsed >= s_motion[i].delay_ms) {
                s_motion[i].state = 2;
                s_motion[i].elapsed_ms = 0;
            }
            continue;
        }

        // 运动阶段
        s_motion[i].elapsed_ms += 20;
        if (s_motion[i].elapsed_ms >= s_motion[i].move_duration) {
            int32_t ang = s_motion[i].target_angle_x10;
            s_motion[i].current_angle_x10 = ang;
            output_servo_angle_x10(i, ang);
            s_motion[i].state = 0;
            continue;
        }

        uint16_t t = (uint16_t)(((uint64_t)s_motion[i].elapsed_ms * 1000) / s_motion[i].move_duration);
        if (t > 1000) t = 1000;
        uint16_t factor = quintic_ease(t);
        uint32_t factor_x10 = (uint32_t)factor * 10;
        int32_t delta = s_motion[i].target_angle_x10 - s_motion[i].start_angle_x10;
        int32_t ang = s_motion[i].start_angle_x10 + (int32_t)((delta * (int64_t)factor_x10) / 10000);
        s_motion[i].current_angle_x10 = ang;
        output_servo_angle_x10(i, ang);
    }
}

/* ========== 内部工具函数 ========== */

static int32_t clamp_physical_angle_x10(int32_t angle_x10, servo_type_t type) {
    if (type == servo_180) {
        if (angle_x10 < -900) return -900;
        if (angle_x10 > 900) return 900;
    } else {
        if (angle_x10 < -1350) return -1350;
        if (angle_x10 > 1350) return 1350;
    }
    return angle_x10;
}

static uint16_t get_servo_pulse_int(servo_type_t type, int angle_int) {
    if (type == servo_270)
        return (uint16_t)(500 + (uint32_t)(angle_int + 135) * 2000 / 270);
    else
        return (uint16_t)(500 + (uint32_t)(angle_int + 90) * 2000 / 180);
}

static void output_servo_angle_x10(uint8_t index, int32_t angle_x10) {
    servo_type_t type = s_servo_map[index].type;
    int angle_int = angle_x10 / 10;
    int remainder = angle_x10 % 10;
    if (remainder < 0) { remainder += 10; angle_int -= 1; }
    uint16_t pulse = get_servo_pulse_int(type, angle_int);
    if (remainder > 0) {
        if (type == servo_270) pulse += interp_delta_270[remainder];
        else pulse += interp_delta_180[remainder];
    }
    __HAL_TIM_SET_COMPARE(s_servo_map[index].htim, s_servo_map[index].channel, pulse);
}

static uint16_t quintic_ease(uint16_t t) {
    if (t >= 1000) return 1000;
    if (t == 0) return 0;
    uint64_t t2 = (uint64_t)t * t;
    uint64_t t3 = t2 * t;
    uint64_t t4 = t3 * t;
    uint64_t t5 = t4 * t;
    uint64_t num = 10ULL * t3 * 1000000ULL - 15ULL * t4 * 1000ULL + 6ULL * t5;
    uint64_t den = 1000000000000ULL;
    return (uint16_t)(num / den);
}

/* ---------- 定时器中断回调 ---------- */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
    if (htim == &htim2) {
        add++;
        smooth_servo_update();
    }
}