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

#include <stdlib.h>
#include <string.h>

#include "esp_log.h"

#include "soc/soc_caps.h"

#include "driver/gpio.h"
#include "driver/rmt_tx.h"
#include "driver/rmt_encoder.h"

#include "ws2812_matrix.h"

/* RMT 通道时钟分辨率: 10MHz (每 tick = 100ns) */
#define RMT_RESOLUTION_HZ (10 * 1000 * 1000)

/**
 * WS2812 位时序 10MHz
 * 0: 高 300ns(3) + 低 800ns(8)
 * 1: 高 700ns(7) + 低 600ns(6)
 */
#define T0H_TICKS 3
#define T0L_TICKS 8
#define T1H_TICKS 7
#define T1L_TICKS 6

/* 复位脉冲宽度, 单位: us, WS2812 要求 >= 50us */
#define RESET_DURATION_US 100

/* 通过子变量的指针获取父结构体的指针 */
#define WS2812_CONTAINER_OF(ptr, type, member) ((type *)((char *)(ptr) - offsetof(type, member)))

/* -------------------------------------------------------------------------- */
/*                                模块全局状态                                 */
/* -------------------------------------------------------------------------- */

typedef struct ws2812_manage_s {
    rmt_encoder_handle_t    encoder;  // RMT  编码器句柄
    rmt_channel_handle_t tx_channel;  // RMT TX 通道句柄

    gpio_num_t      en_io;  // EN(Enable) 引脚
    uint8_t          cols;  // 矩阵列数 (宽)
    uint8_t          rows;  // 矩阵行数 (高)
    uint16_t    total_num;  // 总灯珠数
    uint8_t   wiring_type;  // 走线类型: 0->蛇形走线, 1->平行走线
    uint8_t gamma_enabled;  // Gamma  校正使能

    bool initialized;  // 初始化标志
    uint8_t   *frame;  // GRB 字节序帧缓冲
} ws2812_manage_t;

static const char *TAG = "WS2812_MATRIX";

static ws2812_manage_t s_manage = { 0 };

/* gamma 校正查找表 (2.2) */
static const uint8_t s_gamma_table[256] = {
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01,
    0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x02, 0x02, 0x02, 0x02, 0x02, 0x02, 0x02,
    0x03, 0x03, 0x03, 0x03, 0x03, 0x04, 0x04, 0x04, 0x04, 0x05, 0x05, 0x05, 0x05, 0x06, 0x06, 0x06,
    0x06, 0x07, 0x07, 0x07, 0x08, 0x08, 0x08, 0x09, 0x09, 0x09, 0x0A, 0x0A, 0x0B, 0x0B, 0x0B, 0x0C,
    0x0C, 0x0D, 0x0D, 0x0D, 0x0E, 0x0E, 0x0F, 0x0F, 0x10, 0x10, 0x11, 0x11, 0x12, 0x12, 0x13, 0x13,
    0x14, 0x14, 0x15, 0x16, 0x16, 0x17, 0x17, 0x18, 0x19, 0x19, 0x1A, 0x1A, 0x1B, 0x1C, 0x1C, 0x1D,
    0x1E, 0x1E, 0x1F, 0x20, 0x21, 0x21, 0x22, 0x23, 0x23, 0x24, 0x25, 0x26, 0x27, 0x27, 0x28, 0x29,
    0x2A, 0x2B, 0x2B, 0x2C, 0x2D, 0x2E, 0x2F, 0x30, 0x31, 0x31, 0x32, 0x33, 0x34, 0x35, 0x36, 0x37,
    0x38, 0x39, 0x3A, 0x3B, 0x3C, 0x3D, 0x3E, 0x3F, 0x40, 0x41, 0x42, 0x43, 0x44, 0x45, 0x46, 0x47,
    0x49, 0x4A, 0x4B, 0x4C, 0x4D, 0x4E, 0x4F, 0x51, 0x52, 0x53, 0x54, 0x55, 0x57, 0x58, 0x59, 0x5A,
    0x5B, 0x5D, 0x5E, 0x5F, 0x61, 0x62, 0x63, 0x64, 0x66, 0x67, 0x69, 0x6A, 0x6B, 0x6D, 0x6E, 0x6F,
    0x71, 0x72, 0x74, 0x75, 0x77, 0x78, 0x79, 0x7B, 0x7C, 0x7E, 0x7F, 0x81, 0x82, 0x84, 0x85, 0x87,
    0x89, 0x8A, 0x8C, 0x8D, 0x8F, 0x91, 0x92, 0x94, 0x95, 0x97, 0x99, 0x9A, 0x9C, 0x9E, 0x9F, 0xA1,
    0xA3, 0xA5, 0xA6, 0xA8, 0xAA, 0xAC, 0xAD, 0xAF, 0xB1, 0xB3, 0xB5, 0xB6, 0xB8, 0xBA, 0xBC, 0xBE,
    0xC0, 0xC2, 0xC4, 0xC5, 0xC7, 0xC9, 0xCB, 0xCD, 0xCF, 0xD1, 0xD3, 0xD5, 0xD7, 0xD9, 0xDB, 0xDD,
    0xDF, 0xE1, 0xE3, 0xE5, 0xE7, 0xEA, 0xEC, 0xEE, 0xF0, 0xF2, 0xF4, 0xF6, 0xF8, 0xFB, 0xFD, 0xFF,
};

/* -------------------------------------------------------------------------- */
/*                                自定义编码器                                 */
/* -------------------------------------------------------------------------- */

typedef struct ws2812_encoder_s {
    rmt_encoder_t base;  // 继承自 rmt_encoder_t 的基类成员
    int          state;  // 0->发送数据, 1->发送复位

    rmt_encoder_handle_t  copy_encoder;  // 追加复位脉冲
    rmt_encoder_handle_t bytes_encoder;  // 把 GRB 字节编码成 WS2812 位时序
    rmt_symbol_word_t reset_symbols[1];  // 复位符号
} ws2812_encoder_t;

/**
 * @brief RMT 编码回调: 把 GRB 帧数据编码为 WS2812 位时序并追加复位脉冲
 * 
 * @param encoder      编码器句柄, 通过 base 字段反推自定义结构体
 * @param channel      RMT TX 通道句柄, 透传给内部子编码器
 * @param primary_data 主数据指针, 指向 GRB 帧缓冲
 * @param data_size    主数据长度, 单位: 字节
 * @param ret_state    输出编码状态
 * @return size_t      调用编码生成的 RMT 符号数量
 */
static size_t ws2812_encoder_encode(rmt_encoder_t *encoder, rmt_channel_handle_t channel, const void *primary_data, 
                                    size_t data_size, rmt_encode_state_t *ret_state)
{
    ws2812_encoder_t *ws2812_enc = WS2812_CONTAINER_OF(encoder, ws2812_encoder_t, base);

    rmt_encoder_handle_t bytes_encoder = ws2812_enc->bytes_encoder;
    rmt_encoder_handle_t copy_encoder = ws2812_enc->copy_encoder;
    rmt_encode_state_t session_state = RMT_ENCODING_RESET;
    rmt_encode_state_t state = RMT_ENCODING_RESET;
    size_t encoded_symbols = 0;

    switch (ws2812_enc->state) {
        case 0:
            // 先发送 GRB 数据
            encoded_symbols += bytes_encoder->encode(bytes_encoder, channel, primary_data, data_size, &session_state);
            if (session_state & RMT_ENCODING_COMPLETE) {
                // 数据发送完, 切换到复位阶段
                ws2812_enc->state = 1;
            }
            if (session_state & RMT_ENCODING_MEM_FULL) {
                // 内存已满, 等待下次被调用
                state |= RMT_ENCODING_MEM_FULL;
                break;
            }
            __attribute__((fallthrough));

        case 1:
            // 发送复位脉冲, 重置 session_state, 避免继承上一个子编码器的状态
            session_state = RMT_ENCODING_RESET;
            encoded_symbols += copy_encoder->encode(copy_encoder, channel, ws2812_enc->reset_symbols, 
                                                    sizeof(ws2812_enc->reset_symbols), &session_state);
            if (session_state & RMT_ENCODING_COMPLETE) {
                // 回到初始状态
                ws2812_enc->state = RMT_ENCODING_RESET;
                state |= RMT_ENCODING_COMPLETE;
            }
            if (session_state & RMT_ENCODING_MEM_FULL) {
                // 内存已满, 等待下次被调用
                state |= RMT_ENCODING_MEM_FULL;
                break;
            }
    }

    *ret_state = state;
    return encoded_symbols;
}

/**
 * @brief 重置编码器状态, 为下一次传输做准备
 * 
 * @param encoder 编码器句柄, 通过 base 字段反推自定义结构体
 * @return esp_err_t ESP_OK->成功
 */
static esp_err_t ws2812_encoder_reset(rmt_encoder_t *encoder)
{
    ws2812_encoder_t *ws2812_enc = WS2812_CONTAINER_OF(encoder, ws2812_encoder_t, base);

    rmt_encoder_reset(ws2812_enc->bytes_encoder);
    rmt_encoder_reset(ws2812_enc->copy_encoder);
    ws2812_enc->state = RMT_ENCODING_RESET;
    return ESP_OK;
}

/**
 * @brief 销毁编码器并释放其占用的资源
 * 
 * @param encoder 编码器句柄, 通过 base 字段反推自定义结构体
 * @return esp_err_t ESP_OK->成功
 */
static esp_err_t ws2812_encoder_del(rmt_encoder_t *encoder)
{
    ws2812_encoder_t *ws2812_enc = WS2812_CONTAINER_OF(encoder, ws2812_encoder_t, base);

    rmt_del_encoder(ws2812_enc->bytes_encoder);
    rmt_del_encoder(ws2812_enc->copy_encoder);
    free(ws2812_enc);
    return ESP_OK;
}

/**
 * @brief 创建并初始化 WS2812 自定义编码器
 * 
 * @param ret_encoder 输出参数, 指向 RMT 编码器句柄的指针, 成功时写入新创建的编码器地址
 * @return esp_err_t ESP_OK->成功 | ESP_ERR_NO_MEM->内存不足 | Other->创建子编码器失败
 */
static esp_err_t ws2812_encoder_create(rmt_encoder_handle_t *ret_encoder)
{
    ws2812_encoder_t *enc = rmt_alloc_encoder_mem(sizeof(ws2812_encoder_t));
    if (enc == NULL) {
        return ESP_ERR_NO_MEM;
    }
    memset(enc, 0, sizeof(*enc));

    enc->base.encode = ws2812_encoder_encode;
    enc->base.reset = ws2812_encoder_reset;
    enc->base.del = ws2812_encoder_del;

    esp_err_t ret = ESP_OK;

    // bytes 编码器: 按 WS2812 时序编码每个字节 (GRB 格式, MSB 在前)
    rmt_bytes_encoder_config_t bytes_cfg = {
        .bit0 = {
            .level0 = 1,
            .duration0 = T0H_TICKS,
            .level1 = 0,
            .duration1 = T0L_TICKS,
        },
        .bit1 = {
            .level0 = 1,
            .duration0 = T1H_TICKS,
            .level1 = 0,
            .duration1 = T1L_TICKS,
        },
        .flags.msb_first = 1,
    };
    ret = rmt_new_bytes_encoder(&bytes_cfg, &enc->bytes_encoder);
    if (ret != ESP_OK) {
        goto ERR_EXIT;
    }

    // copy 编码器: 原样拷贝复位符号
    rmt_copy_encoder_config_t copy_cfg = {};
    ret = rmt_new_copy_encoder(&copy_cfg, &enc->copy_encoder);
    if (ret != ESP_OK) {
        goto ERR_EXIT;
    }

    // 复位脉冲: 低电平 RESET_DURATION_US us
    enc->reset_symbols[0] = (rmt_symbol_word_t) {
        .level0 = 0,
        .duration0 = RESET_DURATION_US * RMT_RESOLUTION_HZ / 1000000,
        .level1 = 0,
        .duration1 = 0,
    };

    enc->state = RMT_ENCODING_RESET;

    *ret_encoder = &enc->base;
    return ESP_OK;

ERR_EXIT:

    if (enc->bytes_encoder) {
        rmt_del_encoder(enc->bytes_encoder);
    }
    if (enc->copy_encoder) {
        rmt_del_encoder(enc->copy_encoder);
    }
    free(enc);
    return ret;
}

/* -------------------------------------------------------------------------- */
/*                                内部工具函数                                 */
/* -------------------------------------------------------------------------- */

/**
 * @brief 逻辑坐标 (x, y) -> 物理灯珠索引, 处理蛇形走线
 * 
 * @param x X 坐标
 * @param y Y 坐标
 * @return int 物理灯珠索引
 */
static int ws2812_xy_to_index(int x, int y)
{
    if (x < 0) {
        x = 0;
    }
    else if (x >= s_manage.cols) {
        x = s_manage.cols - 1;
    }

    if (y < 0) {
        y = 0;
    }
    else if (y >= s_manage.rows) {
        y = s_manage.rows - 1;
    }

    // 奇数行反向, 形成 S 形走线
    if (y & 1 && s_manage.wiring_type == 0x00) {
        x = s_manage.cols - 1 - x;
    }

    return y * s_manage.cols + x;
}

/**
 * @brief Gamma 校正
 * 
 * @param v 原始值
 * @return uint8_t 校正值
 */
static inline uint8_t ws2812_apply_gamma(uint8_t v)
{
    return s_manage.gamma_enabled ? s_gamma_table[v] : v;
}

/* -------------------------------------------------------------------------- */
/*                                    API                                     */
/* -------------------------------------------------------------------------- */

/**
 * @brief 初始化 WS2812 矩阵
 * 
 * @param config 配置结构体指针
 * @return esp_err_t ESP_OK->成功 | ESP_ERR_INVALID_STATE->重复初始化 | ESP_ERR_NO_MEM->内存不足 | Other->其它错误
 */
esp_err_t ws2812_matrix_init(ws2812_config_t config)
{
    if (s_manage.initialized == true) {
        return ESP_ERR_INVALID_STATE;
    }

    esp_err_t ret = ESP_OK;

    // 保存配置
    s_manage.en_io = config.en_io;
    s_manage.cols  = config.cols;
    s_manage.rows  = config.rows;
    s_manage.total_num = config.total_num;
    s_manage.wiring_type = config.wiring_type;
    s_manage.gamma_enabled = config.gamma_enabled;

    // 分配帧缓冲: GRB 字节序
    s_manage.frame = malloc((size_t)s_manage.total_num * 3);
    if (s_manage.frame == NULL) {
        ESP_LOGE(TAG, "Failed to allocate frame buffer: %s.", esp_err_to_name(ESP_ERR_NO_MEM));
        return ESP_ERR_NO_MEM;
    }
    memset(s_manage.frame, 0, (size_t)s_manage.total_num * 3);

    // 配置 EN 引脚为输出
    gpio_config_t en_cfg = {
        .pin_bit_mask = 1ULL << s_manage.en_io,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ret = gpio_config(&en_cfg);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to configure EN pin: %s.", esp_err_to_name(ret));
        goto ERR_FREE_FRAME;
    }
    ret = gpio_set_level(s_manage.en_io, 0);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to set EN pin low: %s.", esp_err_to_name(ret));
        goto ERR_RESET_EN;
    }

    // 创建 RMT 编码器
    ret = ws2812_encoder_create(&s_manage.encoder);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to create ws2812 encoder: %s.", esp_err_to_name(ret));
        goto ERR_RESET_EN;
    }

    // 创建 RMT TX 通道, 只占用 1 个 RMT 内存块, 剩余长数据由驱动的阈值中断 + 乒乓机制分段发送
    rmt_tx_channel_config_t tx_cfg = {
        .gpio_num = config.sdo_io,
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = RMT_RESOLUTION_HZ,
        .mem_block_symbols = SOC_RMT_MEM_WORDS_PER_CHANNEL,
        .trans_queue_depth = 4,
        .flags.invert_out = 0,
        .flags.with_dma = 0,
        .flags.allow_pd = 0,
    };

    ret = rmt_new_tx_channel(&tx_cfg, &s_manage.tx_channel);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to create RMT TX channel: %s.", esp_err_to_name(ret));
        goto ERR_DEL_ENCODER;
    }

    ret = rmt_enable(s_manage.tx_channel);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to enable RMT TX channel: %s.", esp_err_to_name(ret));
        goto ERR_DEL_CHANNEL;
    }

    s_manage.initialized = true;

    return ESP_OK;

ERR_DEL_CHANNEL:

    rmt_del_channel(s_manage.tx_channel);
    s_manage.tx_channel = NULL;

ERR_DEL_ENCODER:

    rmt_del_encoder(s_manage.encoder);
    s_manage.encoder = NULL;

ERR_RESET_EN:

    gpio_reset_pin(s_manage.en_io);

ERR_FREE_FRAME:

    free(s_manage.frame);
    s_manage.frame = NULL;

    return ret;
}

/**
 * @brief 反初始化 WS2812 矩阵, 释放全部资源
 * 
 * @return esp_err_t ESP_OK->成功 | ESP_ERR_INVALID_STATE->未初始化
 */
esp_err_t ws2812_matrix_deinit()
{
    if (s_manage.initialized == false) {
        return ESP_ERR_INVALID_STATE;
    }

    // 等待未完成的传输结束, 保证帧缓冲可安全释放
    rmt_tx_wait_all_done(s_manage.tx_channel, -1);

    // 关闭并删除 RMT TX 通道
    rmt_disable(s_manage.tx_channel);
    rmt_del_channel(s_manage.tx_channel);
    s_manage.tx_channel = NULL;

    // 销毁编码器
    rmt_del_encoder(s_manage.encoder);
    s_manage.encoder = NULL;

    // 拉低 EN 并释放 EN 引脚
    gpio_set_level(s_manage.en_io, 0);
    gpio_reset_pin(s_manage.en_io);

    // 释放帧缓冲
    free(s_manage.frame);
    s_manage.frame = NULL;

    // 复位状态, 允许再次初始化
    s_manage.initialized = false;

    return ESP_OK;
}

/**
 * @brief 开启灯板, 拉高使能引脚
 * 
 * @return esp_err_t ESP_OK->成功 | ESP_ERR_INVALID_STATE->未初始化 | Other->其它错误
 */
esp_err_t ws2812_matrix_power_on()
{
    if (!s_manage.initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    return gpio_set_level(s_manage.en_io, 1);
}

/**
 * @brief 关闭灯板, 拉低使能引脚
 * 
 * @return esp_err_t ESP_OK->成功 | ESP_ERR_INVALID_STATE->未初始化 | Other->其它错误
 */
esp_err_t ws2812_matrix_power_off()
{
    if (!s_manage.initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    return gpio_set_level(s_manage.en_io, 0);
}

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
esp_err_t ws2812_matrix_set_pixel(int x, int y, uint8_t r, uint8_t g, uint8_t b)
{
    if (!s_manage.initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    int idx = ws2812_xy_to_index(x, y) * 3;

    // GRB 顺序
    s_manage.frame[idx + 0] = ws2812_apply_gamma(g);
    s_manage.frame[idx + 1] = ws2812_apply_gamma(r);
    s_manage.frame[idx + 2] = ws2812_apply_gamma(b);
    return ESP_OK;
}

/**
 * @brief 设置单个灯珠颜色, 仅写入帧缓冲，需调用 ws2812_matrix_refresh() 生效
 * 
 * @param x 列坐标
 * @param y 行坐标
 * @param color RGB 颜色结构体
 * @return esp_err_t ESP_OK->成功 | ESP_ERR_INVALID_STATE->未初始化
 */
esp_err_t ws2812_matrix_set_pixel_rgb(int x, int y, ws2812_rgb_t color)
{
    return ws2812_matrix_set_pixel(x, y, color.r, color.g, color.b);
}

/**
 * @brief 整屏填充一种颜色, 仅写入帧缓冲，需调用 ws2812_matrix_refresh() 生效
 * 
 * @param r 红色分量
 * @param g 绿色分量
 * @param b 蓝色分量
 * @return esp_err_t ESP_OK->成功 | ESP_ERR_INVALID_STATE->未初始化
 */
esp_err_t ws2812_matrix_fill(uint8_t r, uint8_t g, uint8_t b)
{
    if (!s_manage.initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    uint8_t gr = ws2812_apply_gamma(g);
    uint8_t rr = ws2812_apply_gamma(r);
    uint8_t bb = ws2812_apply_gamma(b);

    for (int i = 0; i < s_manage.total_num; i++) {
        s_manage.frame[i * 3 + 0] = gr;
        s_manage.frame[i * 3 + 1] = rr;
        s_manage.frame[i * 3 + 2] = bb;
    }
    return ESP_OK;
}

/**
 * @brief 整屏填充一种颜色, 仅写入帧缓冲，需调用 ws2812_matrix_refresh() 生效
 * 
 * @param color RGB 颜色结构体
 * @return esp_err_t ESP_OK->成功 | ESP_ERR_INVALID_STATE->未初始化
 */
esp_err_t ws2812_matrix_fill_rgb(ws2812_rgb_t color)
{
    return ws2812_matrix_fill(color.r, color.g, color.b);
}

/**
 * @brief 熄灭所有灯珠, 仅写入帧缓冲，需调用 ws2812_matrix_refresh() 生效
 * 
 * @return esp_err_t ESP_OK->成功 | ESP_ERR_INVALID_STATE->未初始化
 */
esp_err_t ws2812_matrix_clear()
{
    if (!s_manage.initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    memset(s_manage.frame, 0, (size_t)s_manage.total_num * 3);
    return ESP_OK;
}

/**
 * @brief 将当前帧缓冲推送到灯板, 阻塞直至发送完成
 * 
 * @return esp_err_t ESP_OK->成功 | ESP_ERR_INVALID_STATE->未初始化 | Other->其它错误
 */
esp_err_t ws2812_matrix_refresh()
{
    if (!s_manage.initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    rmt_transmit_config_t tx_cfg = {
        .loop_count = 0,
        .flags.eot_level = 0,
    };

    esp_err_t ret = rmt_transmit(s_manage.tx_channel, s_manage.encoder, s_manage.frame, 
                                 (size_t)s_manage.total_num * 3, &tx_cfg);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "RMT transmit failed: %s.", esp_err_to_name(ret));
        return ret;
    }

    // 阻塞等待发送完成, 保证帧缓冲不会在异步发送期间被改写
    return rmt_tx_wait_all_done(s_manage.tx_channel, -1);
}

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
void ws2812_hsv_to_rgb(uint8_t h, uint8_t s, uint8_t v, uint8_t *r, uint8_t *g, uint8_t *b)
{
    uint8_t region = h / 43;
    uint8_t remainder = (h - (region * 43)) * 6;

    uint8_t p = (v * (255 - s)) >> 8;
    uint8_t q = (v * (255 - ((s * remainder) >> 8))) >> 8;
    uint8_t t = (v * (255 - ((s * (255 - remainder)) >> 8))) >> 8;

    switch (region) {
        case 0:
            *r = v;
            *g = t;
            *b = p;
            break;

        case 1:
            *r = q;
            *g = v;
            *b = p;
            break;

        case 2:
            *r = p;
            *g = v;
            *b = t;
            break;

        case 3:
            *r = p;
            *g = q;
            *b = v;
            break;

        case 4:
            *r = t;
            *g = p;
            *b = v;
            break;

        default:
            *r = v;
            *g = p;
            *b = q;
            break;
    }
}