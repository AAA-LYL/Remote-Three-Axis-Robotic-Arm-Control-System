/**
 * @file    usart_control.c
 * @brief   串口命令解析与舵机控制（串口1）
 *          新增：串口2 DMA接收 → 环形缓冲区 → 主循环中通过串口3转发
 */

#include "usart_control.h"
#include "servo_smooth.h"
#include "string.h"
#include "stdio.h"
#include "usart.h"

#define UART_RX_BUF_SIZE  128
#define UART2_RING_SIZE   512   // 环形缓冲区大小

// ========== 串口1（原有）相关变量 ==========
static uint8_t uart1_rx_buf[UART_RX_BUF_SIZE];
static uint8_t uart1_rx_temp[UART_RX_BUF_SIZE];
static uint16_t uart1_rx_len = 0;
static volatile uint8_t uart1_rx_ready = 0;
static volatile uint8_t uart1_busy = 0;

// ========== 串口2 DMA缓冲区与环形缓冲区 ==========
static uint8_t uart2_dma_buf[128];           // DMA接收缓冲区
static uint8_t uart2_ring_buf[UART2_RING_SIZE];
static volatile uint16_t uart2_ring_in = 0;
static volatile uint16_t uart2_ring_out = 0;
static volatile uint8_t uart2_has_data = 0;

// ========== 原有串口1发送函数 ==========
static void uart1_send_string(const char *str) {
    HAL_UART_Transmit(&huart1, (uint8_t *)str, strlen(str), 100);
}

// ========== 原有命令处理函数（完全保持原样） ==========
static void process_command(char *cmd) {
    while (*cmd && *cmd != '#') cmd++;
    if (*cmd != '#') return;

    if (strncmp(cmd, "#S,", 3) == 0) {
        int index; float angle; int time_ms;
        if (sscanf(cmd, "#S,%d,%f,%d", &index, &angle, &time_ms) == 3) {
            if (index >= 0 && index < SMOOTH_SERVO_NUM && time_ms > 0) {
                smooth_servo_set_angle(index, angle, time_ms);
                uart1_send_string("#OK\r\n");
            } else {
                uart1_send_string("#ERR,PARAM\r\n");
            }
        } else {
            uart1_send_string("#ERR,FORMAT\r\n");
        }
    }
    else if (strncmp(cmd, "#AVR,", 5) == 0) {
        float ang[6]; int time_ms;
        if (sscanf(cmd, "#AVR,%f,%f,%f,%f,%f,%f,%d",
                   &ang[0], &ang[1], &ang[2], &ang[3], &ang[4], &ang[5], &time_ms) == 7) {
            if (time_ms > 0) {
                for (int i = 0; i < SMOOTH_SERVO_NUM; i++) {
                    smooth_servo_set_angle_linear(i, ang[i], time_ms);
                }
                uart1_send_string("#OK\r\n");
            } else {
                uart1_send_string("#ERR,PARAM\r\n");
            }
        } else {
            uart1_send_string("#ERR,FORMAT\r\n");
        }
    }
    else if (strncmp(cmd, "#A,", 3) == 0) {
        float ang[6]; int time_ms;
        if (sscanf(cmd, "#A,%f,%f,%f,%f,%f,%f,%d",
                   &ang[0], &ang[1], &ang[2], &ang[3], &ang[4], &ang[5], &time_ms) == 7) {
            if (time_ms > 0) {
                for (int i = 0; i < SMOOTH_SERVO_NUM; i++)
                    smooth_servo_set_angle(i, ang[i], time_ms);
                uart1_send_string("#OK\r\n");
            } else {
                uart1_send_string("#ERR,PARAM\r\n");
            }
        } else {
            uart1_send_string("#ERR,FORMAT\r\n");
        }
    }
    else if (strncmp(cmd, "#P,", 3) == 0) {
        int index;
        if (sscanf(cmd, "#P,%d", &index) == 1 && index >= 0 && index < SMOOTH_SERVO_NUM) {
            smooth_servo_stop(index);
            uart1_send_string("#OK\r\n");
        } else {
            uart1_send_string("#ERR,PARAM\r\n");
        }
    }
    else if (strncmp(cmd, "#PALL", 5) == 0) {
        for (int i = 0; i < SMOOTH_SERVO_NUM; i++) smooth_servo_stop(i);
        uart1_send_string("#OK\r\n");
    }
    else if (strncmp(cmd, "#Q,", 3) == 0) {
        int index;
        if (sscanf(cmd, "#Q,%d", &index) == 1 && index >= 0 && index < SMOOTH_SERVO_NUM) {
            int cur = smooth_servo_get_user_angle(index);
            char resp[32];
            sprintf(resp, "#R,%d,%d\r\n", index, cur);
            uart1_send_string(resp);
        } else {
            uart1_send_string("#ERR,PARAM\r\n");
        }
    }
    else if (strncmp(cmd, "#QALL", 5) == 0) {
        char resp[64];
        int a[6];
        for (int i = 0; i < 6; i++) a[i] = smooth_servo_get_user_angle(i);
        sprintf(resp, "#RA,%d,%d,%d,%d,%d,%d\r\n", a[0], a[1], a[2], a[3], a[4], a[5]);
        uart1_send_string(resp);
    }
    else {
        uart1_send_string("#ERR,CMD\r\n");
    }
}

// ========== 主循环处理函数（处理串口1命令 + 串口2转发） ==========
void uart_control_process(void) {
    // 1. 转发串口2数据到串口3（非阻塞，一次最多一帧）
    if (uart2_has_data) {
        uint8_t tmp[256];
        uint16_t count = 0;
        // 从环形缓冲区取出一整帧（以实际收到的长度为准，这里取出所有连续数据）
        while (uart2_ring_in != uart2_ring_out && count < sizeof(tmp)-1) {
            tmp[count++] = uart2_ring_buf[uart2_ring_out];
            uart2_ring_out = (uart2_ring_out + 1) % UART2_RING_SIZE;
        }
        if (count > 0) {
            HAL_UART_Transmit(&huart3, tmp, count, 10); // 短超时，避免阻塞
        }
        if (uart2_ring_in == uart2_ring_out) uart2_has_data = 0;
    }

    // 2. 原有串口1命令处理（完全不变）
    if (uart1_rx_ready == 0) return;
    uart1_busy = 1;
    uart1_rx_ready = 0;
    uart1_rx_temp[uart1_rx_len] = '\0';

    char *line = strtok((char *)uart1_rx_temp, "\n");
    while (line != NULL) {
        char *cr = strchr(line, '\r');
        if (cr) *cr = '\0';
        if (strlen(line) > 0) {
            process_command(line);
        }
        line = strtok(NULL, "\n");
    }

    HAL_UART_DMAStop(&huart1);
    HAL_UARTEx_ReceiveToIdle_DMA(&huart1, uart1_rx_buf, UART_RX_BUF_SIZE);
    uart1_busy = 0;
}

// ========== DMA空闲中断回调（只做快速拷贝，不阻塞） ==========
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size) {
    // 串口1：原有处理
    //HAL_GPIO_TogglePin(bsp_led_GPIO_Port, bsp_led_Pin);
    if (huart == &huart1 && Size > 0 && Size <= UART_RX_BUF_SIZE) {
        if (uart1_busy) return;
        memcpy(uart1_rx_temp, uart1_rx_buf, Size);
        uart1_rx_len = Size;
        uart1_rx_ready = 1;
    }
    // 串口2：接收数据，放入环形缓冲区（快速，不阻塞）
    else if (huart == &huart2 && Size > 0 && Size <= 128) {



        for (uint16_t i = 0; i < Size; i++) {
            uint16_t next = (uart2_ring_in + 1) % UART2_RING_SIZE;
            if (next != uart2_ring_out) {
                uart2_ring_buf[uart2_ring_in] = uart2_dma_buf[i];
                uart2_ring_in = next;
                uart2_has_data = 1;
            } else {
                // 缓冲区满，丢弃该字节（可根据需要增加错误计数）
                break;
            }
        }
        // 重启串口2接收
        HAL_UARTEx_ReceiveToIdle_DMA(&huart2, uart2_dma_buf, 128);
    }
}

// ========== 初始化：串口1 DMA接收 ==========
void uart_control_init(void) {
    uart1_rx_ready = 0;
    uart1_busy = 0;
    HAL_UARTEx_ReceiveToIdle_DMA(&huart1, uart1_rx_buf, UART_RX_BUF_SIZE);
}

// ========== 启动串口2转发（仅启动DMA接收） ==========
void uart2_forward_init(void) {
    uart2_ring_in = 0;
    uart2_ring_out = 0;
    uart2_has_data = 0;
    HAL_UARTEx_ReceiveToIdle_DMA(&huart2, uart2_dma_buf, 128);
}