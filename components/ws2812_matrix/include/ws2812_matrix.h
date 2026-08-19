/*
 * WS2812 矩阵灯板驱动
 *
 * 原理:
 *     - 帧缓冲以 GRB 字节序存储, 共 NUM * 3 字节
 *     - 使用 RMT 内置 bytes 编码器把 GRB 字节编码为 WS2812 的 0/1 位时序,
 *       再用 copy 编码器追加一个复位脉冲(低电平 > 50us)
 *     - ESP32-C3 的 RMT 不支持 DMA, 但驱动通过 阈值中断 + 乒乓缓冲 在发送
 *       过程中分段填充内存, 可以一次性发送任意长度的灯带数据
 *     - 支持使用 Gamma 2.2 进行色彩校正
 *
 * 本模块基于 ESP-IDF RMT 驱动 `esp_driver_rmt`.
 */

#pragma once

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

#include "esp_err.h"
#include "hal/gpio_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 矩阵列数 (宽) */
#ifndef WS2812_MATRIX_COLS
#define WS2812_MATRIX_COLS 8
#endif

/* 矩阵行数 (高) */
#ifndef WS2812_MATRIX_ROWS
#define WS2812_MATRIX_ROWS 8
#endif

/* 总灯珠数 */
#ifndef WS2812_MATRIX_NUM
#define WS2812_MATRIX_NUM (WS2812_MATRIX_ROWS * WS2812_MATRIX_COLS)
#endif

/* 数据总线走线类型 */
#ifndef WS2812_MATRIX_WIRING_TYPE
#define WS2812_MATRIX_WIRING_TYPE 1
#endif

/* 默认配置 */
#define WS2812_CONFIG_DEFAULT() { \
        .en_io  = GPIO_NUM_0, \
        .sdo_io = GPIO_NUM_4, \
        .cols = WS2812_MATRIX_COLS, \
        .rows = WS2812_MATRIX_ROWS, \
        .total_num = WS2812_MATRIX_NUM, \
        .wiring_type = WS2812_MATRIX_WIRING_TYPE, \
        .gamma_enabled = 1, \
    }

/* RGB 颜色(0x00~0xFF, 未做 gamma 校正的原始值 */
typedef struct ws2812_rgb_s {
    uint8_t r;
    uint8_t g;
    uint8_t b;
} ws2812_rgb_t;

/* WS2812 引脚与参数配置结构体 */
typedef struct ws2812_config_s {
    gpio_num_t      en_io;  // EN(Enable) 引脚
    gpio_num_t     sdo_io;  // SD(Serial Data Output) 引脚

    uint8_t          cols;  // 矩阵列数 (宽)
    uint8_t          rows;  // 矩阵行数 (高)
    uint16_t    total_num;  // 总灯珠数
    uint8_t   wiring_type;  // 走线类型: 0->蛇形走线, 1->平行走线
    uint8_t gamma_enabled;  // Gamma  校正使能
} ws2812_config_t;

/**
 * @brief 初始化 WS2812 矩阵
 * 
 * @param config 配置结构体指针
 * @return esp_err_t ESP_OK->成功 | ESP_ERR_INVALID_STATE->重复初始化 | ESP_ERR_NO_MEM->内存不足 | Other->其它错误
 */
esp_err_t ws2812_matrix_init(ws2812_config_t config);

/**
 * @brief 反初始化 WS2812 矩阵, 释放全部资源
 * 
 * @return esp_err_t ESP_OK->成功 | ESP_ERR_INVALID_STATE->未初始化
 */
esp_err_t ws2812_matrix_deinit();

/**
 * @brief 开启灯板, 拉高使能引脚
 * 
 * @return esp_err_t ESP_OK->成功 | ESP_ERR_INVALID_STATE->未初始化 | Other->其它错误
 */
esp_err_t ws2812_matrix_power_on();

/**
 * @brief 关闭灯板, 拉低使能引脚
 * 
 * @return esp_err_t ESP_OK->成功 | ESP_ERR_INVALID_STATE->未初始化 | Other->其它错误
 */
esp_err_t ws2812_matrix_power_off();

/**
 * @brief 设置单个灯珠颜色, 仅写入帧缓冲，需调用 ws2812_matrix_refresh() 生效
 * 
 * @param x 列坐标
 * @param y 行坐标
 * @param r 红色分量
 * @param g 绿色分量
 * @param b 蓝色分量
 * @return esp_err_t ESP_OK->成功 | ESP_ERR_INVALID_STATE->未初始化
 */
esp_err_t ws2812_matrix_set_pixel(int x, int y, uint8_t r, uint8_t g, uint8_t b);

/**
 * @brief 设置单个灯珠颜色, 仅写入帧缓冲，需调用 ws2812_matrix_refresh() 生效
 * 
 * @param x 列坐标
 * @param y 行坐标
 * @param color RGB 颜色结构体
 * @return esp_err_t ESP_OK->成功 | ESP_ERR_INVALID_STATE->未初始化
 */
esp_err_t ws2812_matrix_set_pixel_rgb(int x, int y, ws2812_rgb_t color);

/**
 * @brief 整屏填充一种颜色, 仅写入帧缓冲，需调用 ws2812_matrix_refresh() 生效
 * 
 * @param r 红色分量
 * @param g 绿色分量
 * @param b 蓝色分量
 * @return esp_err_t ESP_OK->成功 | ESP_ERR_INVALID_STATE->未初始化
 */
esp_err_t ws2812_matrix_fill(uint8_t r, uint8_t g, uint8_t b);

/**
 * @brief 整屏填充一种颜色, 仅写入帧缓冲，需调用 ws2812_matrix_refresh() 生效
 * 
 * @param color RGB 颜色结构体
 * @return esp_err_t ESP_OK->成功 | ESP_ERR_INVALID_STATE->未初始化
 */
esp_err_t ws2812_matrix_fill_rgb(ws2812_rgb_t color);

/**
 * @brief 熄灭所有灯珠, 仅写入帧缓冲，需调用 ws2812_matrix_refresh() 生效
 * 
 * @return esp_err_t ESP_OK->成功 | ESP_ERR_INVALID_STATE->未初始化
 */
esp_err_t ws2812_matrix_clear();

/**
 * @brief 将当前帧缓冲推送到灯板, 阻塞直至发送完成
 * 
 * @return esp_err_t ESP_OK->成功 | ESP_ERR_INVALID_STATE->未初始化 | Other->其它错误
 */
esp_err_t ws2812_matrix_refresh();

/**
 * @brief 将 HSV (色相/饱和度/明度) 转换为 RGB
 * 
 * @param h 色相
 * @param s 饱和度
 * @param v 明度
 * @param r 输出红色分量
 * @param g 输出绿色分量
 * @param b 输出蓝色分量
 */
void ws2812_hsv_to_rgb(uint8_t h, uint8_t s, uint8_t v, uint8_t *r, uint8_t *g, uint8_t *b);

#ifdef __cplusplus
}
#endif