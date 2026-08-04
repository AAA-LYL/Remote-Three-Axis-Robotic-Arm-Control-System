/**
 * @file    servo_smooth.h
 * @brief   六轴机械臂舵机平滑控制接口
 *          - 支持绝对角度指令 #A（五次多项式平滑）
 *          - 支持指数平滑跟踪指令 #AVR（速度连续，无停顿）
 *          - 20ms 定时更新，错峰启动
 */

#ifndef __SERVO_SMOOTH_H__
#define __SERVO_SMOOTH_H__

#include <tim.h>
#include <gpio.h>
#include <dma.h>
#include <stdint.h>
#include "pwm.h"

#define SMOOTH_SERVO_NUM    6   /**< 舵机数量 */

/** @brief 初始化舵机控制模块（上电后调用一次） */
void smooth_servo_init(void);

/**
 * @brief  设置舵机目标角度（五次多项式平滑模式，兼容旧指令 #A）
 * @param  index       舵机索引 0~5
 * @param  angle       用户目标角度（度）
 * @param  duration_ms 运动时长（毫秒）
 */
void smooth_servo_set_angle(uint8_t index, float angle, uint16_t duration_ms);

/**
 * @brief  设置舵机目标角度（指数平滑模式，用于 #AVR 指令）
 * @param  index       舵机索引 0~5
 * @param  angle       用户目标角度（度）
 * @param  duration_ms 本参数保留但不使用（指数平滑时间常数由内部宏定义控制）
 */
void smooth_servo_set_angle_linear(uint8_t index, float angle, uint16_t duration_ms);

/** @brief 停止指定舵机运动 */
void smooth_servo_stop(uint8_t index);

/** @brief 查询指定舵机是否在运动中 */
uint8_t smooth_servo_is_moving(uint8_t index);

/** @brief 获取当前物理角度（度，整数） */
int smooth_servo_get_current_angle(uint8_t index);

/** @brief 20ms 定时更新入口（在定时器中断中调用） */
void smooth_servo_update(void);

/** @brief 获取用户角度（用于查询指令响应） */
int smooth_servo_get_user_angle(uint8_t index);

#endif