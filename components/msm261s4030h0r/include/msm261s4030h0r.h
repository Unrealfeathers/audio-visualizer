/*
 * MSM261S4030H0R I2S 数字 MEMS 麦克风模块
 *
 * 麦克风输出标准 I2S (Philips) 格式的 24 位数字音频:
 *     - 数据在 WS 低电平期间为左声道, 高电平期间为右声道
 *     - 24 位数据在 32 位时隙内左对齐, 数据位于高位, 低 8 位为 0x00
 *     - BCLK 由主机提供, 典型帧长 = 2 槽 x 32 bit = 64 BCLK/帧
 *
 * 本模块基于 ESP-IDF I2S 驱动 `esp_driver_i2s` 的 STD 模式,
 * 以 32-bit 时隙接收数据, 并内置 24 位 -> 16 位 样本转换, 方便后续进行 FFT.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>
#include <stdbool.h>

#include "esp_err.h"
#include "driver/gpio.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 采样率, 单位: Hz (MSM261S4030H0R 支持 8K ~ 48K) */
#ifndef MSM261S4030H0R_SAMPLE_RATE
#define MSM261S4030H0R_SAMPLE_RATE 16000
#endif

/* DMA 缓冲区数量 */
#ifndef MSM261S4030H0R_DMA_DESC_NUM
#define MSM261S4030H0R_DMA_DESC_NUM 4
#endif

/* 每个 DMA 缓冲区的帧数, 1 帧 = 左 + 右两个槽 */
#ifndef MSM261S4030H0R_DMA_FRAME_NUM
#define MSM261S4030H0R_DMA_FRAME_NUM 256
#endif

/* 单次最多读取的样本个数 */
#ifndef MSM261S4030H0R_MAX_SAMPLES
#define MSM261S4030H0R_MAX_SAMPLES 512
#endif

/* 单次读取超时时间, 单位: ms */
#ifndef MSM261S4030H0R_READ_TIMEOUT_MS
#define MSM261S4030H0R_READ_TIMEOUT_MS 1000
#endif

/* 默认配置 */
#define MSM261S4030H0R_CONFIG_DEFAULT() { \
        .en_io   = GPIO_NUM_1, \
        .ws_io   = GPIO_NUM_7, \
        .sdo_io  = GPIO_NUM_5, \
        .bclk_io = GPIO_NUM_6, \
        .sample_rate     = MSM261S4030H0R_SAMPLE_RATE,     \
        .mic_on_left     = true,                           \
        .dma_desc_num    = MSM261S4030H0R_DMA_DESC_NUM,    \
        .dma_frame_num   = MSM261S4030H0R_DMA_FRAME_NUM,   \
        .read_timeout_ms = MSM261S4030H0R_READ_TIMEOUT_MS, \
    }

/* 麦克风引脚与工作参数配置结构体 */
typedef struct msm261s4030h0r_config_s {
    gpio_num_t   en_io;  // EN(Enable) 引脚
    gpio_num_t   ws_io;  // I2S WS(Word Select) 引脚
    gpio_num_t  sdo_io;  // I2S SD(Serial Data Output) 引脚
    gpio_num_t bclk_io;  // I2S BCLK(Base Clock) 引脚

    uint16_t     sample_rate;  // 采样率, 单位: Hz
    bool         mic_on_left;  // true: 数据在左槽 (WS->Low), false: 数据在右槽(WS->High)
    uint8_t     dma_desc_num;  // DMA 缓冲区数量, 建议 4~6 个
    uint16_t   dma_frame_num;  // 每个 DMA 缓冲区的帧数

    uint16_t read_timeout_ms;  // 单次读取总超时时间, 单位: ms; 为 0 表示非阻塞模式
} msm261s4030h0r_config_t;

/**
 * @brief MSM261S4030H0R 麦克风初始化, 分配 I2S RX 通道并以 STD 模式配置
 * 
 * @param cfg 配置结构体指针
 * @return esp_err_t ESP_OK->成功 | ESP_ERR_INVALID_ARG->参数非法 | Other->驱动底层错误
 */
esp_err_t msm261s4030h0r_init(const msm261s4030h0r_config_t *cfg);

/**
 * @brief MSM261S4030H0R 麦克风反初始化
 * 
 * @return esp_err_t ESP_OK->成功 | ESP_ERR_INVALID_STATE->未初始化
 */
esp_err_t msm261s4030h0r_deinit();

/**
 * @brief 启动采样: 使能 I2S RX 通道, 开始输出 BCLK/WS 时钟
 * 
 * @return esp_err_t ESP_OK->成功 | ESP_ERR_INVALID_STATE->未初始化 | Other->底层错误
 */
esp_err_t msm261s4030h0r_start();

/**
 * @brief 停止采样: 关闭 BCLK/WS 时钟, 通道回到 READY 状态
 * 
 * @return esp_err_t ESP_OK->成功 | ESP_ERR_INVALID_STATE->未初始化 | Other->底层错误
 */
esp_err_t msm261s4030h0r_stop();

/**
 * @brief 读取单声道音频样本, 自动完成 24 位 -> 16 位转换
 * 
 * @param buf          输出缓冲区, 存放 int16_t 有符号样本, 容量须 >= samples
 * @param samples      期望读取的样本个数, 最大为 MSM261S4030H0R_MAX_SAMPLES
 * @param samples_read 实际读到的样本个数, 可为 NULL
 * @return esp_err_t ESP_OK->成功
 *                 | ESP_ERR_INVALID_ARG->buf 为 NULL 或 samples 超过上限
 *                 | ESP_ERR_TIMEOUT->超时且未读到任何数据
 *                 | ESP_ERR_INVALID_STATE->未初始化或通道未启动
 */
esp_err_t msm261s4030h0r_read(int16_t *buf, size_t samples, size_t *samples_read);

/**
 * @brief 读取原始 I2S 数据, 32 位/槽, 左右声道交织, 未做转换.
 *        每个帧占 8 字节: 前 4 字节为左槽, 后 4 字节为右槽.
 * 
 * @param buf        输出缓冲区
 * @param bytes      期望读取的字节数, 应为 sizeof(uint32_t) 的倍数
 * @param bytes_read 实际读到的字节数, 可为 NULL
 * @return esp_err_t ESP_OK->成功
 *                 | ESP_ERR_INVALID_ARG->buf 为 NULL 或 bytes 非 4 的倍数
 *                 | ESP_ERR_INVALID_STATE->未初始化或通道未启动
 */
esp_err_t msm261s4030h0r_read_raw(void *buf, size_t bytes, size_t *bytes_read);

#ifdef __cplusplus
}
#endif