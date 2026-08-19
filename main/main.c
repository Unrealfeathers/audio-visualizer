#include <math.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_log.h"
#include "dsps_fft2r.h"
#include "driver/gpio.h"

#include "ws2812_matrix.h"
#include "msm261s4030h0r.h"

/* -------------------------------------------------------------------------- */
/*                                FFT 相关参数                                 */
/* -------------------------------------------------------------------------- */

/* FFT 点数, 需为 2 的整数次幂 */
#define FFT_SIZE 256

/* 频谱柱数, 等于矩阵列数 */
#define NUM_BARS WS2812_MATRIX_COLS

/* 峰值亮点控制 */
#define PEAK_RELEASE     0.06f  // 峰直下落速率 (0~1), 越小回落越慢越平滑
#define PEAK_HOLD_FRAMES 8      // 峰值悬停帧数, 悬停耗时 = PEAK_HOLD_FRAMES * 16ms, 悬停可消除微小抖动造成的频闪

/* 灵敏度控制 */
#define NOISE_FLOOR      0.2f  // 噪底相对值 (0~1), 作为动态压缩的起点
#define GAIN_SENSITIVITY 2.0f  // 对数压缩增益, 越大越敏感
#define BRIGHTNESS       30    // 整体亮度上限 (0~255)

/* 高频固定干扰抑制: 对每个频段的中心频率做降权, 压制电路/时钟串扰 */
#define HIGH_FREQ_ATTEN  1.0f    // 最高频段的保留比例 (0~1)
#define HIGH_FREQ_START  3000.0f // 频率超过该值 (Hz) 开始降权

/* 柱高时间平滑: 上升快, 下降慢 */
#define LEVEL_ATTACK     0.60f  // 柱高上升速率 (0~1), 越大越快响应音乐
#define LEVEL_RELEASE    0.10f  // 柱高下降速率 (0~1), 越小回落越慢越柔和

/* 自适应噪底跟踪速率 */
#define NOISE_ATTACK     0.05f  // 噪底上升速率, 越小越能滤除持续干扰
#define NOISE_RELEASE    0.10f  // 噪底下降速率, 越大以快速跟随更低谷底

/* -------------------------------------------------------------------------- */
/*                                  全局状态                                   */
/* -------------------------------------------------------------------------- */

static const char *TAG = "main";

/* 按键: 默认上拉, 按下为低电平 */
#define KEY_IO GPIO_NUM_8
static bool s_stopped = false;
static bool s_key_last_pressed = false;

/* FFT 复数缓冲: [Re0, Im0, Re1, Im1, ... Re{N-1}, Im{N-1}].
 * ESP-DSP dsps_fft2r_fc32() 要求交织存储 */
static float s_fft[FFT_SIZE * 2];

/* 8 列柱状高度, 及峰值保持状态 */
static float    s_bars[NUM_BARS];  // 每列的柱状高度
static float   s_peaks[NUM_BARS];  // 每列的柱状峰值保持状态
static int s_peak_hold[NUM_BARS];  // 每列的悬停帧计数器

/* 柱高时间平滑状态 */
static float s_level_smooth[NUM_BARS];

/* 每个频段的自适应噪底, 用于抑制固定的高频干扰 */
static float s_noise_floor[NUM_BARS];

/* 预计算的频段边界与每列 bin 范围 */
static float s_edges[NUM_BARS + 1];
static int     s_bin_low[NUM_BARS];
static int    s_bin_high[NUM_BARS];

/* 0(红), 32(橙), 64(黄), 96(绿), 128(青), 160(蓝), 205(紫), 235(品红) */
static const uint8_t s_rainbow_hues[8] = { 0, 32, 64, 96, 128, 160, 205, 235 };

/* -------------------------------------------------------------------------- */
/*                                内部工具函数                                 */
/* -------------------------------------------------------------------------- */

/**
 * @brief 预计算对数频段边界与每列对应的 bin 范围
 * 
 */
static void spectrum_prepare_bands()
{
    const float f_min = 150.0f;
    const float f_max = 7000.0f;
    const int max_bin = FFT_SIZE / 2 - 1;

    float ratio = logf(f_max / f_min);
    for (int i = 0; i <= NUM_BARS; i++) {
        s_edges[i] = f_min * expf(ratio * (float)i / (float)NUM_BARS);
    }

    for (int col = 0; col < NUM_BARS; col++) {
        float f_lo = s_edges[col];
        float f_hi = s_edges[col + 1];
        int lo = (int)ceilf(f_lo / MSM261S4030H0R_SAMPLE_RATE * FFT_SIZE);
        int hi = (int)floorf(f_hi / MSM261S4030H0R_SAMPLE_RATE * FFT_SIZE);

        if (lo < 1) {
            lo = 1;
        }
        if (hi > max_bin) {
            hi = max_bin;
        }
        if (lo > hi) {
            lo = hi;
        }

        s_bin_low[col] = lo;
        s_bin_high[col] = hi;
    }
}

/**
 * @brief 根据 FFT 结果计算各频段能量, 映射到 8 个柱状的高度
 * 
 */
static void spectrum_analyze()
{
    for (int col = 0; col < NUM_BARS; col++) {
        // 从交织复数数组读取频段内最大幅值
        float mag_max = 0.0f;
        for (int b = s_bin_low[col]; b <= s_bin_high[col]; b++) {
            float re = s_fft[b * 2 + 0];
            float im = s_fft[b * 2 + 1];
            float mag = sqrtf(re * re + im * im);
            if (mag > mag_max) {
                mag_max = mag;
            }
        }

        // 归一化: FFT 幅值与点数成正比, 除以 FFT_SIZE/2 得到大致信号幅度
        float normalized = mag_max / (float)(FFT_SIZE / 2);

        // 高频固定干扰降权: 超出 HIGH_FREQ_START 的频段按线性衰减, 用频段中心频率 f_center 判断, 越往高频压得越多
        float f_center = (s_edges[col] + s_edges[col + 1]) * 0.5f;
        if (f_center > HIGH_FREQ_START) {
            // f_center 到 f_max 之间线性映射: [1 -> HIGH_FREQ_ATTEN]
            float t = (f_center - HIGH_FREQ_START) / (7000.0f - HIGH_FREQ_START);
            if (t > 1.0f) t = 1.0f;
            float w = 1.0f - (1.0f - HIGH_FREQ_ATTEN) * t;
            normalized *= w;
        }

        // 自适应噪底: 慢速上升追踪长期均值(噪声), 快速下降追踪真实信号谷底;
        // 若当前值高于噪底不多, 说明是持续噪声, 会被 "减掉";
        // 若明显高于噪底, 则是真实音频信号;
        if (normalized > s_noise_floor[col]) {
            // 慢速上升(接近噪底): 若当前值接近历史噪底, 缓慢抬高噪底
            s_noise_floor[col] += NOISE_ATTACK * (normalized - s_noise_floor[col]);
        } else {
            // 快速下降: 出现更低谷底时, 快速压低噪底
            s_noise_floor[col] += NOISE_RELEASE * (normalized - s_noise_floor[col]);
        }

        // 减去跟踪到的噪底: 持续偏高的频段(5/6/7 列)其噪底也高, 被自动抵消
        float signal = normalized - s_noise_floor[col];
        if (signal <= NOISE_FLOOR) {
            signal = 0.0f;
        } else {
            signal = (signal - NOISE_FLOOR) / (1.0f - NOISE_FLOOR);
        }
        if (signal > 1.0f) signal = 1.0f;

        // 对数压缩到 [0,1]
        float level = logf(1.0f + signal * GAIN_SENSITIVITY)
                    / logf(1.0f + GAIN_SENSITIVITY);
        if (level > 1.0f) level = 1.0f;
        if (level < 0.0f) level = 0.0f;

        // 时间平滑: 上升快、下降慢, 避免亮度忽亮忽灭显得晃动
        float alpha = (level >= s_level_smooth[col]) ? LEVEL_ATTACK : LEVEL_RELEASE;
        s_level_smooth[col] += alpha * (level - s_level_smooth[col]);

        // 映射到浮点高度, 用于后续平滑动画
        s_bars[col] = s_level_smooth[col] * (float)WS2812_MATRIX_ROWS;
    }
}

/**
 * @brief 将柱状数据渲染到灯板, 包含峰值保持与下落
 * 
 */
static void spectrum_render()
{
    ws2812_matrix_clear();

    for (int col = 0; col < NUM_BARS; col++) {
        int height = (int)(s_bars[col] + 0.5f);
        if (height > WS2812_MATRIX_ROWS) height = WS2812_MATRIX_ROWS;
        if (height < 0) height = 0;

        // 峰值亮点: 增加悬停机制消除高频闪烁
        float bar = s_bars[col];
        
        // 加上 0.1f 的浮点容差, 防止浮点数微小波动也打断悬停
        if (bar >= s_peaks[col] - 0.1f) {
            // 柱高推平或超过当前峰值 -> 峰值立刻跟上, 并重置悬停时间
            s_peaks[col] = bar;
            s_peak_hold[col] = PEAK_HOLD_FRAMES;
        } else {
            // 柱高低于峰值 -> 判断是否还在悬停期
            if (s_peak_hold[col] > 0) {
                s_peak_hold[col]--; // 保持高度不变，帧数递减
            } else {
                // 悬停结束, 峰值开始缓慢回落
                s_peaks[col] += PEAK_RELEASE * (bar - s_peaks[col]);
            }
        }

        uint8_t r, g, b;
        uint8_t hue = s_rainbow_hues[col];
        ws2812_hsv_to_rgb(hue, 255, BRIGHTNESS, &r, &g, &b);

        // 绘制柱体, 从底向上
        for (int y = 0; y < height; y++) {
            int row = WS2812_MATRIX_ROWS - 1 - y;  // 底部为最高行号
            ws2812_matrix_set_pixel(col, row, r, g, b);
        }

        // 绘制峰值亮点
        int peak = (int)(s_peaks[col] + 0.5f);
        if (peak < height) {
            peak = height;
        }
        if (peak > WS2812_MATRIX_ROWS) {
            peak = WS2812_MATRIX_ROWS;
        }
        if (peak > 0) {
            int row = WS2812_MATRIX_ROWS - peak;
            uint8_t pw = (uint8_t)(BRIGHTNESS * 3 / 4);
            ws2812_matrix_set_pixel(col, row, pw, pw, pw);
        }
    }

    ws2812_matrix_refresh();
}

/* -------------------------------------------------------------------------- */
/*                                   主流程                                    */
/* -------------------------------------------------------------------------- */

void app_main()
{
    esp_err_t    ret = ESP_OK;
    int16_t samples[FFT_SIZE];

    ws2812_config_t led_cfg = WS2812_CONFIG_DEFAULT();
    ret = ws2812_matrix_init(led_cfg);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to init ws2812 matrix: %s.", esp_err_to_name(ret));
        return;
    }

    ret = ws2812_matrix_power_on();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to open ws2812 matrix power: %s.", esp_err_to_name(ret));
        return;
    }

    msm261s4030h0r_config_t mic_cfg = MSM261S4030H0R_CONFIG_DEFAULT();
    ret = msm261s4030h0r_init(&mic_cfg);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to init mic: %s.", esp_err_to_name(ret));
        return;
    }

    ret = msm261s4030h0r_start();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to start mic sample: %s.", esp_err_to_name(ret));
        return;
    }

    ret = dsps_fft2r_init_fc32(NULL, CONFIG_DSP_MAX_FFT_SIZE);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to init dsp fft: %s.", esp_err_to_name(ret));
        return;
    }

    memset(s_bars, 0, sizeof(s_bars));
    memset(s_peaks, 0, sizeof(s_peaks));
    memset(s_peak_hold, 0, sizeof(s_peak_hold));
    memset(s_level_smooth, 0, sizeof(s_level_smooth));

    // 初始化自适应噪底为一个较小的正数, 预计算频段边界
    for (int col = 0; col < NUM_BARS; col++) {
        s_noise_floor[col] = NOISE_FLOOR;
    }
    spectrum_prepare_bands();

    // 配置按键引脚
    gpio_config_t key_cfg = {
        .pin_bit_mask = 1ULL << KEY_IO,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&key_cfg);

    ESP_LOGI(TAG, "Spectrum light started: %d FFT points @ %d Hz.", FFT_SIZE, MSM261S4030H0R_SAMPLE_RATE);

    while (1) {
        // 按键检测
        bool key_pressed = (gpio_get_level(KEY_IO) == 0);
        if (key_pressed && !s_key_last_pressed) {
            if (s_stopped) {
                // 重新上电灯板, 重启采样
                ws2812_matrix_power_on();
                ws2812_matrix_clear();
                ws2812_matrix_refresh();

                // 重置动画状态, 让柱体从零重新爬升
                memset(s_bars, 0, sizeof(s_bars));
                memset(s_peaks, 0, sizeof(s_peaks));
                memset(s_peak_hold, 0, sizeof(s_peak_hold));
                memset(s_level_smooth, 0, sizeof(s_level_smooth));

                ret = msm261s4030h0r_start();
                if (ret != ESP_OK) {
                    ESP_LOGW(TAG, "Failed to restart mic sample: %s.", esp_err_to_name(ret));
                }

                s_stopped = false;
                ESP_LOGI(TAG, "Key pressed, resuming sampling and refreshing.");
            } else {
                // 停止采样, 熄灭灯板并断电
                msm261s4030h0r_stop();

                ws2812_matrix_clear();
                ws2812_matrix_refresh();
                ws2812_matrix_power_off();

                s_stopped = true;
                ESP_LOGI(TAG, "Key pressed, stopping sampling and turning off LEDs.");
            }
        }
        s_key_last_pressed = key_pressed;

        // 如果已停止则不再采样或刷新, 低频轮询按键
        if (s_stopped) {
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }

        size_t samples_read = 0;
        ret = msm261s4030h0r_read(samples, FFT_SIZE, &samples_read);
        if (ret == ESP_ERR_TIMEOUT || samples_read == 0) {
            goto NEXT_LOOP;
        }

        if (ret != ESP_OK) {
            ESP_LOGW(TAG, "Mic read returned %s (%u samples).", esp_err_to_name(ret), (unsigned)samples_read);
            if (samples_read == 0) {
                goto NEXT_LOOP;
            }
        }

        // 计算直流偏置
        float dc_offset = 0.0f;
        for (int i = 0; i < (int)samples_read; i++) {
            dc_offset += (float)samples[i];
        }
        dc_offset /= (float)samples_read;

        // 填充输入, 减去直流偏置, 加 Hann 窗
        for (int i = 0; i < FFT_SIZE; i++) {
            float w = 0.5f * (1.0f - cosf(2.0f * (float)M_PI * (float)i / (float)(FFT_SIZE - 1)));
            if (i < (int)samples_read) {
                s_fft[i * 2 + 0] = ((float)samples[i] - dc_offset) * w;
            } else {
                s_fft[i * 2 + 0] = 0.0f;
            }
            s_fft[i * 2 + 1] = 0.0f;
        }

        // 执行 FFT 计算
        dsps_fft2r_fc32(s_fft, FFT_SIZE);

        // 执行位反转, 将频谱恢复为自然的从低到高顺序
        dsps_bit_rev2r_fc32(s_fft, FFT_SIZE);

        spectrum_analyze();
        spectrum_render();

NEXT_LOOP:

        vTaskDelay(pdMS_TO_TICKS(16));
    }
}