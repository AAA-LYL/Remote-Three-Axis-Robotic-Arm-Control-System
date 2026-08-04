#ifndef USART_CONTROL_H
#define USART_CONTROL_H

#include "main.h"

void uart_control_init(void);
void uart_control_process(void);
void uart2_forward_init(void);   // 新增：启动串口2→串口3转发


#endif
/*
 * @brief 串口控制命令说明（USART1，115200bps，8N1）
 * 
 *  帧格式：以 '#' 开头，字段以 ',' 分隔，以 "\r\n" 结尾
 *  索引范围：0~5（对应硬件舵机1~6）
 *  角度单位：度（支持一位小数），时间单位：毫秒
 * 
 *  命令一览：
 *    #S,<index>,<angle>,<time>        – 设置单个舵机平滑运动到指定角度
 *    #A,<a0>,<a1>,<a2>,<a3>,<a4>,<a5>,<time> – 设置全部6个舵机，运动时间相同
 *    #P,<index>                      – 立即停止指定舵机
 *    #PALL                           – 立即停止所有舵机
 *    #Q,<index>                      – 查询指定舵机当前物理角度（返回 #R,<index>,<angle>）
 *    #QALL                           – 查询全部舵机当前物理角度（返回 #RA,<a0>,...,<a5>）
 * 
 *  示例：
 *    #S,3,45,2500       // 4号舵机在2.5秒内转到45°
 *    #A,0,0,0,0,0,0,2000 // 所有舵机归零，用时2秒
 *    #QALL               // 查询所有舵机角度
 */