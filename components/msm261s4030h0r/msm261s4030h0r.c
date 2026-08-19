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

#include "esp_err.h"
#include "esp_log.h"

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include "driver/i2s_std.h"
#include "driver/i2s_common.h"

#include "msm261s4030h0r.h"

/* 单帧 = 左 + 右 两个 32 位槽 */
#define FRAME_WORDS (2)
#define FRAME_BYTES (FRAME_WORDS * sizeof(uint32_t))

/* -------------------------------------------------------------------------- */
/*                                模块全局状态                                 */
/* -------------------------------------------------------------------------- */

typedef struct msm261s4030h0r_manage_s {
    bool     running;  // 采样运行标志
    bool initialized;  // 初始化标志
    bool mic_on_left;  // true->左声道 | false->右声道

    uint16_t         read_timeout_ms;  // 单次读取总超时时间
    gpio_num_t                 en_io;  // EN(Enable) 引脚
    i2s_chan_handle_t rx_chan_handle;  // I2S RX 通道句柄
    SemaphoreHandle_t      read_lock;  // 读取互斥锁

    uint32_t chunk[MSM261S4030H0R_MAX_SAMPLES * FRAME_WORDS];  // 读取转换用临时缓冲
} msm261s4030h0r_manage_t;

static const char *TAG = "MSM261S4030H0R";

static msm261s4030h0r_manage_t s_manage = { 0 };

/* -------------------------------------------------------------------------- */
/*                                内部工具函数                                 */
/* -------------------------------------------------------------------------- */

/**
 * @brief 校验引脚与工作参数配置是否合法
 * 
 * @param cfg 配置结构体指针
 * @return esp_err_t ESP_OK->成功 | ESP_ERR_INVALID_ARG->参数非法
 */
static esp_err_t msm261s4030h0r_validate_cfg(const msm261s4030h0r_config_t *cfg)
{
    esp_err_t ret = ESP_OK;

    if (cfg == NULL) {
        ret = ESP_ERR_INVALID_ARG;
        goto ERROR_EXIT;
    }

    if (cfg->en_io < GPIO_NUM_NC || cfg->en_io >= GPIO_NUM_MAX) {
        ret = ESP_ERR_INVALID_ARG;
        goto ERROR_EXIT;
    }

    if (cfg->ws_io < 0 || cfg->ws_io >= GPIO_NUM_MAX || 
        cfg->sdo_io < 0 || cfg->sdo_io >= GPIO_NUM_MAX || 
        cfg->bclk_io < 0 || cfg->bclk_io >= GPIO_NUM_MAX) {
        ret = ESP_ERR_INVALID_ARG;
        goto ERROR_EXIT;
    }

    if (cfg->sample_rate <= 0) {
        ret = ESP_ERR_INVALID_ARG;
        goto ERROR_EXIT;
    }

    if (cfg->dma_desc_num <= 0 || cfg->dma_frame_num <= 0) {
        ret = ESP_ERR_INVALID_ARG;
        goto ERROR_EXIT;
    }

ERROR_EXIT:

    return ret;
}

/* -------------------------------------------------------------------------- */
/*                                    API                                     */
/* -------------------------------------------------------------------------- */

/**
 * @brief MSM261S4030H0R 麦克风初始化, 分配 I2S RX 通道并以 STD 模式配置
 * 
 * @param cfg 配置结构体指针
 * @return esp_err_t ESP_OK->成功 | ESP_ERR_INVALID_ARG->参数非法 | Other->驱动底层错误
 */
esp_err_t msm261s4030h0r_init(const msm261s4030h0r_config_t *cfg)
{
    esp_err_t ret = msm261s4030h0r_validate_cfg(cfg);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Invalid config: %s.", esp_err_to_name(ret));
        goto ERROR_EXIT;
    }

    // 若已初始化则先释放, 便于重新配置
    if (s_manage.initialized) {
        ret = msm261s4030h0r_deinit();
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "Failed to deinit: %s.", esp_err_to_name(ret));
            goto ERROR_EXIT;
        }
    }

    // 分配 I2S RX 通道
    i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_AUTO, I2S_ROLE_MASTER);
    chan_cfg.dma_desc_num  =  cfg->dma_desc_num;
    chan_cfg.dma_frame_num = cfg->dma_frame_num;

    ret = i2s_new_channel(&chan_cfg, NULL, &s_manage.rx_chan_handle);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to create new i2s channel: %s.", esp_err_to_name(ret));
        goto ERROR_EXIT;
    }

    // 设置 STD 模式: Philips 格式, 32-bit 时隙, 左右声道
    i2s_std_config_t std_cfg = {
        .clk_cfg  = I2S_STD_CLK_DEFAULT_CONFIG(cfg->sample_rate),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_STEREO),
        .gpio_cfg = {
            .mclk = I2S_GPIO_UNUSED,
            .bclk = cfg->bclk_io,
            .ws   = cfg->ws_io,
            .dout = I2S_GPIO_UNUSED,
            .din  = cfg->sdo_io,
        },
    };

    ret = i2s_channel_init_std_mode(s_manage.rx_chan_handle, &std_cfg);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to set i2s channel to std mode: %s.", esp_err_to_name(ret));
        i2s_del_channel(s_manage.rx_chan_handle);
        s_manage.rx_chan_handle = NULL;
        goto ERROR_EXIT;
    }

    if (cfg->en_io > GPIO_NUM_NC && cfg->en_io < GPIO_NUM_MAX) {
        s_manage.en_io = cfg->en_io;
        gpio_config_t en_cfg = {
            .pin_bit_mask = 1ULL << s_manage.en_io,
            .mode         = GPIO_MODE_OUTPUT,
            .pull_up_en   = GPIO_PULLUP_DISABLE,
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .intr_type    = GPIO_INTR_DISABLE,
        };
        gpio_config(&en_cfg);
        gpio_set_level(s_manage.en_io, 0);
    } else {
        s_manage.en_io = GPIO_NUM_NC;
    }

    s_manage.read_lock = xSemaphoreCreateMutex();
    if (s_manage.read_lock == NULL) {
        ret = ESP_ERR_NO_MEM;
        ESP_LOGE(TAG, "Failed to create read lock.");
        if (s_manage.en_io != GPIO_NUM_NC) {
            gpio_set_level(s_manage.en_io, 0);
            gpio_reset_pin(s_manage.en_io);
            s_manage.en_io = GPIO_NUM_NC;
        }
        i2s_channel_disable(s_manage.rx_chan_handle);
        i2s_del_channel(s_manage.rx_chan_handle);
        s_manage.rx_chan_handle = NULL;
        goto ERROR_EXIT;
    }

    s_manage.running = false;
    s_manage.initialized = true;
    s_manage.mic_on_left = cfg->mic_on_left;
    s_manage.read_timeout_ms = cfg->read_timeout_ms;

    ESP_LOGI(TAG, "MSM261S4030H0R module initialized successfully.");

ERROR_EXIT:

    return ret;
}

/**
 * @brief MSM261S4030H0R 麦克风反初始化
 * 
 * @return esp_err_t ESP_OK->成功 | ESP_ERR_INVALID_STATE->未初始化
 */
esp_err_t msm261s4030h0r_deinit()
{
    if (s_manage.initialized == false || s_manage.rx_chan_handle == NULL) {
        ESP_LOGE(TAG, "Not initialized module.");
        return ESP_ERR_INVALID_STATE;
    }

    esp_err_t ret = i2s_channel_disable(s_manage.rx_chan_handle);
    if (ret != ESP_OK && ret != ESP_ERR_INVALID_STATE) {
        ESP_LOGW(TAG, "Failed to disable i2s channel: %s.", esp_err_to_name(ret));
    }

    ret = i2s_del_channel(s_manage.rx_chan_handle);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "Failed to delete i2s channel: %s.", esp_err_to_name(ret));
    }

    if (s_manage.read_lock != NULL) {
        vSemaphoreDelete(s_manage.read_lock);
        s_manage.read_lock = NULL;
    }

    if (s_manage.en_io != GPIO_NUM_NC) {
        gpio_set_level(s_manage.en_io, 0);
        gpio_reset_pin(s_manage.en_io);
        s_manage.en_io = GPIO_NUM_NC;
    }

    s_manage.running        = false;
    s_manage.initialized    = false;
    s_manage.rx_chan_handle =  NULL;

    return ESP_OK;
}

/**
 * @brief 启动采样: 使能 I2S RX 通道, 开始输出 BCLK/WS 时钟
 * 
 * @return esp_err_t ESP_OK->成功 | ESP_ERR_INVALID_STATE->未初始化 | Other->底层错误
 */
esp_err_t msm261s4030h0r_start()
{
    if (s_manage.initialized == false || s_manage.rx_chan_handle == NULL) {
        ESP_LOGE(TAG, "Not initialized module.");
        return ESP_ERR_INVALID_STATE;
    }

    if (s_manage.running) {
        ESP_LOGW(TAG, "Already started, skip.");
        return ESP_OK;
    }

    if (s_manage.en_io != GPIO_NUM_NC) {
        gpio_set_level(s_manage.en_io, 1);
    }

    esp_err_t ret = i2s_channel_enable(s_manage.rx_chan_handle);
    if (ret == ESP_OK) {
        s_manage.running = true;
    } else {
        ESP_LOGE(TAG, "Failed to enable i2s channel: %s.", esp_err_to_name(ret));
    }

    return ret;
}

/**
 * @brief 停止采样: 关闭 BCLK/WS 时钟, 通道回到 READY 状态
 * 
 * @return esp_err_t ESP_OK->成功 | ESP_ERR_INVALID_STATE->未初始化 | Other->底层错误
 */
esp_err_t msm261s4030h0r_stop()
{
    if (s_manage.initialized == false || s_manage.rx_chan_handle == NULL) {
        ESP_LOGE(TAG, "Not initialized module.");
        return ESP_ERR_INVALID_STATE;
    }

    if (s_manage.running == false) {
        ESP_LOGW(TAG, "Already stopped, skip.");
        return ESP_OK;
    }

    if (s_manage.en_io != GPIO_NUM_NC) {
        gpio_set_level(s_manage.en_io, 0);
    }

    esp_err_t ret = i2s_channel_disable(s_manage.rx_chan_handle);
    if (ret == ESP_OK) {
        s_manage.running = false;
    } else {
        ESP_LOGE(TAG, "Failed to disable i2s channel: %s.", esp_err_to_name(ret));
    }

    return ret;
}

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
esp_err_t msm261s4030h0r_read(int16_t *buf, size_t samples, size_t *samples_read)
{
    if (buf == NULL || samples > MSM261S4030H0R_MAX_SAMPLES) {
        ESP_LOGE(TAG, "Invalid argument: buf=%p, samples=%u (max %u).",
                 (void *)buf, (unsigned)samples, (unsigned)MSM261S4030H0R_MAX_SAMPLES);
        return ESP_ERR_INVALID_ARG;
    }

    esp_err_t ret = ESP_OK;

    if (s_manage.initialized == false || s_manage.rx_chan_handle == NULL) {
        ESP_LOGE(TAG, "Not initialized module.");
        return ESP_ERR_INVALID_STATE;
    }

    if (samples_read != NULL) {
        *samples_read = 0;
    }

    if (s_manage.read_lock != NULL) {
        xSemaphoreTake(s_manage.read_lock, portMAX_DELAY);
    }

    const size_t slot = s_manage.mic_on_left ? 0 : 1;

    size_t read_bytes = 0;
    ret = i2s_channel_read(s_manage.rx_chan_handle, s_manage.chunk, samples * FRAME_BYTES, 
                          &read_bytes, s_manage.read_timeout_ms);

    size_t out = read_bytes / FRAME_BYTES;
    for (size_t i = 0; i < out; i++) {
        uint32_t w = s_manage.chunk[i * FRAME_WORDS + slot];
        // 24 位数据左对齐于 32 位字的高位, 取高 16 位得到 16 位样本
        buf[i] = (int16_t)(w >> 16);
    }

    if (ret != ESP_OK && out > 0) {
        ESP_LOGW(TAG, "Partial read: got %u/%u samples (err: %s).", (unsigned)out, (unsigned)samples, esp_err_to_name(ret));
        ret = ESP_OK;
    } else if (out == 0 && ret == ESP_OK && samples != 0) {
        ret = ESP_ERR_TIMEOUT;
    }

    if (s_manage.read_lock != NULL) {
        xSemaphoreGive(s_manage.read_lock);
    }

    if (samples_read != NULL) {
        *samples_read = out;
    }

    return ret;
}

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
esp_err_t msm261s4030h0r_read_raw(void *buf, size_t bytes, size_t *bytes_read)
{
    if (buf == NULL || bytes == 0 || (bytes % sizeof(uint32_t)) != 0) {
        ESP_LOGE(TAG, "Invalid argument: buf=%p, bytes=%u (must be multiple of 4).", (void *)buf, (unsigned)bytes);
        return ESP_ERR_INVALID_ARG;
    }

    if (s_manage.initialized == false || s_manage.rx_chan_handle == NULL) {
        ESP_LOGE(TAG, "Not initialized module.");
        return ESP_ERR_INVALID_STATE;
    }

    if (s_manage.read_lock != NULL) {
        xSemaphoreTake(s_manage.read_lock, portMAX_DELAY);
    }

    size_t read_bytes = 0;
    esp_err_t ret = i2s_channel_read(s_manage.rx_chan_handle, buf, bytes, &read_bytes, s_manage.read_timeout_ms);

    if (s_manage.read_lock != NULL) {
        xSemaphoreGive(s_manage.read_lock);
    }

    if (bytes_read != NULL) {
        *bytes_read = read_bytes;
    }

    return ret;
}