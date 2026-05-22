/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    adc.c
  * @brief   This file provides code for the configuration
  *          of the ADC instances.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "adc.h"

/* USER CODE BEGIN 0 */
#include "dac.h"
#include "tim.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

/* ADC module flow:
 * 1) ADC_Measurement_Start(): start the TIM3-triggered ADC DMA pipeline.
 * 2) DMA half/full callbacks queue one stable half-frame for the main loop.
 * 3) ADC_ProcessIfReady(): calculate Vpp, frequency, waveform type, and phase.
 * 4) Filter sweep mode explicitly re-syncs the ADC frame to the DAC phase at
 *    each new frequency so phase output is not affected by interrupt latency.
 */

/* Public DMA buffer and ready flag kept for display/main compatibility. */
uint16_t adc_buf[ADC_BUF_SIZE];
volatile uint8_t adc_cplt_flag = 0;

/* Phase metadata captured with each accepted DMA half-frame. */
static volatile uint8_t adc_ready_phase_valid = 0U;
static volatile float adc_ready_phase_start_rad = 0.0f;
static volatile float adc_ready_phase_step_rad = 0.0f;

/* DAC-referenced sample counter used by filter-sweep phase measurement. */
static volatile uint32_t adc_phase_next_sample = 0U;
static volatile float adc_phase_origin_rad = 0.0f;
static volatile float adc_phase_freq_hz = 0.0f;

/* Measurement configuration. Keep threshold changes deliberate and tested. */
#define ADC_PROCESS_SIZE              (ADC_BUF_SIZE / 2U)
#define ADC_FRAME_QUEUE_INTERVAL_MS   15U
#define ADC_WAVE_MIN_VPP_CODES        24.0f
#define ADC_WAVE_MIN_SAMPLES_PERIOD   8.0f
#define ADC_WAVE_GOOD_SAMPLES_PERIOD  12.0f
#define ADC_TIM2_HIGH_PRIORITY_HZ     5000.0f
#define ADC_FREQ_MIN_VALID_HZ         5.0f
#define ADC_FREQ_HOLD_MS              800U
#define ADC_EXT_FREQ_MIN_HZ           9.0f
#define ADC_EXT_FREQ_MAX_HZ           305000.0f
#define ADC_EXT_LOW_GEAR_ENTER_HZ     60.0f
#define ADC_EXT_LOW_GEAR_EXIT_HZ      90.0f
#define ADC_EXT_MIN_OUTPUT_CYCLES     1.8f
#define ADC_EXT_MIN_WAVE_SPP          3.0f
#define ADC_TIM2_LOW_PRIORITY_HZ      1000.0f
#define ADC_LOW_SCAN_DETECT_FRAMES    4U
#define ADC_LOW_SCAN_RELEASE_HZ       120.0f
#define ADC_LOW_FREQ_SAMPLE_RATE      5000.0f
#define ADC_LOW_FREQ_TIM3_ARR         16800U
#define ADC_HIGH_FREQ_SPARSE_SPP      18.0f
#define ADC_HIGH_FREQ_STABLE_SPP      32.0f
#define ADC_SQUARE_LOCK_FREQ_HZ       45000.0f
#define ADC_HIGH_FREQ_SAMPLE_RATE     1012048.2f
#define ADC_HIGH_FREQ_TIM3_ARR        83U
#define ADC_CLASS_MIN_CYCLES          2.0f
#define ADC_CLASS_MIN_SPP             6.0f
#define ADC_CLASS_HARMONIC_MAX_RATIO  0.45f
#define ADC_CLASS_HARMONIC_MARGIN     0.48f
#define ADC_CLASS_MIN_FUND_CODES      8.0f
#define ADC_CLASS_SQUARE_HF_HZ        100000.0f
#define ADC_CLASS_SQUARE_HF_SCORE     45.0f
#define ADC_TRIANGLE_TRIMMED_VPP_RATIO 0.90f
#define ADC_TRIANGLE_RATIO_LIMIT      0.945f
#define ADC_TRIANGLE_RATIO_LIMIT_SPARSE 0.900f
#define ADC_SQUARE_K_LIMIT            0.82f
#define ADC_SQUARE_MID_BAND_MAX       0.36f
#define ADC_SQUARE_LOW_SLOPE_MIN      0.22f
#define ADC_SQUARE_EDGE_CREST_MIN     1.85f
#define ADC_SQUARE_HOLD_FRAMES        24U
#define ADC_TIMER_CLOCK_HZ            84000000.0f
#define ADC_PHASE_MIN_VPP_CODES       24.0f
#define ADC_PHASE_MIN_FIT_PEAK_CODES  10.0f
#define ADC_PHASE_MIN_FIT_TO_VPP      0.25f
#define ADC_PHASE_MIN_COHERENCE       0.72f
#define ADC_PHASE_TWO_PI              6.28318530718f
#define ADC_PHASE_RAD_TO_DEG          57.2957795131f

#define ADC_WAVE_UNKNOWN              0U
#define ADC_WAVE_SQUARE               1U
#define ADC_WAVE_SINE                 2U
#define ADC_WAVE_TRIANGLE             3U

/* Internal DMA processing state. */
static uint16_t adc_proc_buf[ADC_PROCESS_SIZE];
static volatile uint8_t adc_discard_halves = 0U;
static volatile uint32_t adc_dropped_halves = 0U;
static volatile uint32_t adc_last_queue_tick = 0U;
static uint8_t adc_debug_enabled = 1U;
static uint8_t adc_auto_gear_enabled = 1U;
static uint8_t adc_freq_source_reset_request = 0U;
static uint8_t adc_low_freq_scan_request = 0U;
static uint8_t adc_low_freq_scan_score = 0U;
static WaveformInfo_t waveform_stable_info = {0};
static uint8_t waveform_pending_type = 0U;
static uint8_t waveform_pending_count = 0U;
static uint8_t waveform_unknown_hold_count = 0U;

/* Public measurement state used by display, main loop, and diagnostics. */
float current_sample_rate = 100000.0f;
uint8_t current_gear = 2;   /* 5=5k, 1=20k, 2=100k, 3=500k, 4=1M */
float global_freq = 0.0f;
float global_vpp = 0.0f;
float global_phase_deg = 0.0f;
float global_phase_quality = 0.0f;
uint8_t global_phase_valid = 0U;
const char *global_wave_name = "Unknown";
uint8_t high_freq_hint = 0;      // 高频提示标志：1=检测到可能的高频信号
uint8_t ext_freq_valid = 0U;
uint8_t ext_vpp_valid = 0U;
uint8_t ext_wave_valid = 0U;
uint8_t ext_measure_limited = 0U;

/* 新增频率变量 */
float freq_adc = 0.0f;           // ADC过零检测频率
float freq_tim2 = 0.0f;          // TIM2输入捕获频率
float freq_stable = 0.0f;        // 稳定频率（低通滤波）
float freq_final = 0.0f;         // 最终输出频率
FreqSource_t current_freq_source = FREQ_SOURCE_ADC;  // 当前频率源

/* 新增状态变量 */
GearState_t gear_state = {
    .current_gear = 2,           // 默认100k档位
    .pending_gear = 2,
    .debounce_count = 0,
    .gear_start_time = 0,
    .gear_locked = 0,
    .freq_hysteresis_high = 3500.0f,  // 默认升档阈值3.5kHz
    .freq_hysteresis_low = 2500.0f    // 默认降档阈值2.5kHz
};

WaveformInfo_t wave_info = {0};  // 波形识别信息

/* 快速选择算法辅助函数 - 分区函数 */
static const char *ADC_WaveName(uint8_t wave_type)
{
  switch (wave_type) {
    case ADC_WAVE_SQUARE:
      return "Square";
    case ADC_WAVE_SINE:
      return "Sine";
    case ADC_WAVE_TRIANGLE:
      return "Triangle";
    default:
      return "Unknown";
  }
}

static void ADC_ResetWaveInfo(void)
{
  wave_info.wave_type = ADC_WAVE_UNKNOWN;
  wave_info.confidence = 0U;
  global_wave_name = ADC_WaveName(ADC_WAVE_UNKNOWN);
}

static void ADC_ResetWaveformStabilizer(void)
{
  waveform_stable_info.wave_type = ADC_WAVE_UNKNOWN;
  waveform_stable_info.confidence = 0U;
  waveform_stable_info.K_factor = 0.0f;
  waveform_stable_info.flat_top_ratio = 0.0f;
  waveform_stable_info.slope_variance = 0.0f;
  waveform_stable_info.zero_cross_regularity = 0.0f;
  waveform_pending_type = ADC_WAVE_UNKNOWN;
  waveform_pending_count = 0U;
  waveform_unknown_hold_count = 0U;
}

static void ADC_ResetExternalSignalFlags(void)
{
  ext_freq_valid = 0U;
  ext_vpp_valid = 0U;
  ext_wave_valid = 0U;
  ext_measure_limited = 0U;
  adc_low_freq_scan_request = 0U;
  adc_low_freq_scan_score = 0U;
}

static void ADC_ResetFrameOutputs(void)
{
  freq_adc = 0.0f;
  global_freq = 0.0f;
  global_vpp = 0.0f;
  global_phase_deg = 0.0f;
  global_phase_quality = 0.0f;
  global_phase_valid = 0U;
  ADC_ResetWaveInfo();
  ADC_ResetExternalSignalFlags();
}

static float ADC_WrapRadians(float value)
{
  while (value > 3.14159265359f) {
    value -= ADC_PHASE_TWO_PI;
  }
  while (value < -3.14159265359f) {
    value += ADC_PHASE_TWO_PI;
  }
  return value;
}

static float ADC_WrapDegrees(float value)
{
  while (value > 180.0f) {
    value -= 360.0f;
  }
  while (value < -180.0f) {
    value += 360.0f;
  }
  return value;
}

static uint8_t ADC_IsValidGear(uint8_t gear)
{
  return (((gear >= 1U) && (gear <= 4U)) || (gear == 5U));
}

static uint8_t ADC_SelectGearForFrequency(uint32_t freq_hz)
{
  if (freq_hz < (uint32_t)ADC_EXT_LOW_GEAR_ENTER_HZ) {
    return 5U;
  }
  if (freq_hz < 300U) {
    return 1U;
  }
  if (freq_hz < 2500U) {
    return 2U;
  }
  if (freq_hz < 20000U) {
    return 3U;
  }
  return 4U;
}

static uint8_t ADC_SelectFilterSweepGearForFrequency(uint32_t freq_hz)
{
  if (freq_hz < 100U) {
    return 1U;
  }
  return 2U;
}

typedef struct {
  float mid;
  float rms;
  float rough_vpp;
  float robust_vpp;
  float max_diff;
} ADC_FrameStats_t;

static int Partition(uint16_t arr[], int left, int right, int pivot_index)
{
    uint16_t pivot_value = arr[pivot_index];
    // 将枢轴移到最右边
    uint16_t temp = arr[pivot_index];
    arr[pivot_index] = arr[right];
    arr[right] = temp;

    int store_index = left;
    for (int i = left; i < right; i++) {
        if (arr[i] < pivot_value) {
            temp = arr[store_index];
            arr[store_index] = arr[i];
            arr[i] = temp;
            store_index++;
        }
    }

    // 将枢轴移到正确位置
    temp = arr[store_index];
    arr[store_index] = arr[right];
    arr[right] = temp;

    return store_index;
}

/* 快速选择算法（迭代版本）- 返回第k小元素的位置 */
static int QuickSelect(uint16_t arr[], int left, int right, int k)
{
    while (left < right) {
        if (left == right) {
            return left;
        }

        // 选择枢轴（中间位置）
        int pivot_index = left + (right - left) / 2;
        pivot_index = Partition(arr, left, right, pivot_index);

        if (k == pivot_index) {
            return k;
        } else if (k < pivot_index) {
            right = pivot_index - 1;
        } else {
            left = pivot_index + 1;
        }
    }
    return left;
}

/**
  * @brief  稳健Vpp计算算法（上10%/下10%百分位平均法）
  * @param  buffer: ADC数据缓冲区
  * @param  size: 缓冲区大小
  * @return Vpp值（ADC码）
  * @note   不依赖波形识别，适合各种波形和噪声环境
  */
static float CalculateVpp_Robust(uint16_t buffer[], uint32_t size)
{
    // 1. 复制数据到临时数组（避免修改原始数据）
    static uint16_t sorted_buf[ADC_BUF_SIZE];
    if (size > ADC_BUF_SIZE) {
        size = ADC_BUF_SIZE;
    }

    for (uint32_t i = 0; i < size; i++) {
        sorted_buf[i] = buffer[i];
    }

    // 2. 计算分位索引
    uint32_t lower_idx = size * 10 / 100;      // 下10%分位
    uint32_t upper_idx = size * 90 / 100;      // 上90%分位（相当于下90%）

    // 3. 使用快速选择找到分位值
    int lower_pos = QuickSelect(sorted_buf, 0, size - 1, lower_idx);
    int upper_pos = QuickSelect(sorted_buf, 0, size - 1, upper_idx);

    uint16_t lower_value = sorted_buf[lower_pos];
    uint16_t upper_value = sorted_buf[upper_pos];

    // 4. 计算下10%和上10%的平均值
    float lower_sum = 0.0f;
    float upper_sum = 0.0f;
    uint32_t lower_count = 0;
    uint32_t upper_count = 0;

    for (uint32_t i = 0; i < size; i++) {
        uint16_t val = buffer[i];
        if (val <= lower_value) {
            lower_sum += val;
            lower_count++;
        }
        if (val >= upper_value) {
            upper_sum += val;
            upper_count++;
        }
    }

    // 5. 计算平均值
    float lower_avg = (lower_count > 0) ? (lower_sum / lower_count) : lower_value;
    float upper_avg = (upper_count > 0) ? (upper_sum / upper_count) : upper_value;

    // 6. Vpp = 上10%平均值 - 下10%平均值
    float vpp_codes = upper_avg - lower_avg;

    // 7. 有效性检查
    if (vpp_codes < 0.0f) {
        vpp_codes = 0.0f;
    }

    return vpp_codes;
}

/**
  * @brief  计算平顶占比（方波特征）
  * @param  buffer: ADC数据缓冲区
  * @param  size: 缓冲区大小
  * @param  mid_val: 信号中值
  * @param  vpp: 峰峰值（ADC码）
  * @return 平顶占比（0.0-1.0）
  * @note   检测信号顶部和底部平坦区域的比例，方波通常有高平顶占比
  */
static ADC_FrameStats_t ADC_CalculateFrameStats(uint16_t buffer[], uint32_t size)
{
  ADC_FrameStats_t stats = {0};
  uint32_t sum = 0U;
  uint16_t max_val = 0U;
  uint16_t min_val = 4095U;

  for (uint32_t i = 0U; i < size; i++) {
    uint16_t sample = buffer[i];
    sum += sample;
    if (sample > max_val) max_val = sample;
    if (sample < min_val) min_val = sample;
  }

  stats.mid = (float)sum / (float)size;
  float sum_sq = 0.0f;
  float prev_sample = (float)buffer[0] - stats.mid;

  for (uint32_t i = 0U; i < size; i++) {
    float normalized = (float)buffer[i] - stats.mid;
    sum_sq += normalized * normalized;

    if (i > 0U) {
      float diff = fabsf(normalized - prev_sample);
      if (diff > stats.max_diff) {
        stats.max_diff = diff;
      }
    }
    prev_sample = normalized;
  }

  stats.rms = sqrtf(sum_sq / (float)size);
  stats.rough_vpp = (float)(max_val - min_val);
  stats.robust_vpp = CalculateVpp_Robust(buffer, size);
  if (stats.robust_vpp < 0.0f) {
    stats.robust_vpp = 0.0f;
  }

  return stats;
}

static float CalculateFlatTopRatio(uint16_t buffer[], uint32_t size, float mid_val, float vpp)
{
    if (vpp < 10.0f) {
        return 0.0f;  // 信号太小，无法判断
    }

    // 定义平顶阈值：距离极值10%Vpp以内为平顶
    float flat_threshold = vpp * 0.1f;
    if (flat_threshold < 3.0f) {
        flat_threshold = 3.0f;  // 最小阈值
    }

    // 找到最大值和最小值
    uint16_t max_val = 0;
    uint16_t min_val = 4095;
    for (uint32_t i = 0; i < size; i++) {
        if (buffer[i] > max_val) max_val = buffer[i];
        if (buffer[i] < min_val) min_val = buffer[i];
    }

    // 统计平顶样本数
    uint32_t flat_count = 0;
    for (uint32_t i = 0; i < size; i++) {
        float val = (float)buffer[i];
        if (val >= ((float)max_val - flat_threshold) ||
            val <= ((float)min_val + flat_threshold)) {
            flat_count++;
        }
    }

    return (float)flat_count / size;
}

static float CalculateMidBandRatio(uint16_t buffer[], uint32_t size, float mid_val, float vpp)
{
    if ((size == 0U) || (vpp < 10.0f)) {
        return 0.0f;
    }

    float threshold = vpp * 0.20f;
    uint32_t mid_count = 0U;

    for (uint32_t i = 0; i < size; i++) {
        if (fabsf((float)buffer[i] - mid_val) <= threshold) {
            mid_count++;
        }
    }

    return (float)mid_count / (float)size;
}

static float CalculateLargeStepRatio(uint16_t buffer[], uint32_t size, float vpp)
{
    if ((size < 2U) || (vpp < 10.0f)) {
        return 0.0f;
    }

    float threshold = vpp * 0.35f;
    uint32_t jump_count = 0U;

    for (uint32_t i = 1U; i < size; i++) {
        if (fabsf((float)buffer[i] - (float)buffer[i - 1U]) >= threshold) {
            jump_count++;
        }
    }

    return (float)jump_count / (float)(size - 1U);
}

static float CalculateLowSlopeRatio(uint16_t buffer[], uint32_t size, float vpp)
{
    if ((size < 2U) || (vpp < 10.0f)) {
        return 0.0f;
    }

    float threshold = vpp * 0.04f;
    if (threshold < 2.0f) {
        threshold = 2.0f;
    }

    uint32_t low_count = 0U;
    for (uint32_t i = 1U; i < size; i++) {
        if (fabsf((float)buffer[i] - (float)buffer[i - 1U]) <= threshold) {
            low_count++;
        }
    }

    return (float)low_count / (float)(size - 1U);
}

static float CalculateDerivativeCrest(uint16_t buffer[], uint32_t size)
{
    if (size < 2U) {
        return 0.0f;
    }

    float max_diff = 0.0f;
    float sum_sq = 0.0f;

    for (uint32_t i = 1U; i < size; i++) {
        float diff = fabsf((float)buffer[i] - (float)buffer[i - 1U]);
        if (diff > max_diff) {
            max_diff = diff;
        }
        sum_sq += diff * diff;
    }

    if (sum_sq <= 1e-6f) {
        return 0.0f;
    }

    float rms_diff = sqrtf(sum_sq / (float)(size - 1U));
    return (rms_diff > 1e-6f) ? (max_diff / rms_diff) : 0.0f;
}

/**
  * @brief  计算斜率方差（三角波特征）
  * @param  buffer: ADC数据缓冲区
  * @param  size: 缓冲区大小
  * @return 斜率方差（0.0-1.0），越小表示斜率越恒定
  * @note   三角波的斜率变化较小，正弦波和方波的斜率变化较大
  */
static float CalculateSlopeVariance(uint16_t buffer[], uint32_t size)
{
    if (size < 3) {
        return 1.0f;  // 样本不足
    }

    // 计算差分（斜率）
    float sum = 0.0f;
    float sum_sq = 0.0f;
    uint32_t diff_count = 0;

    for (uint32_t i = 1; i < size; i++) {
        float diff = (float)buffer[i] - (float)buffer[i-1];
        sum += diff;
        sum_sq += diff * diff;
        diff_count++;
    }

    if (diff_count == 0) {
        return 1.0f;
    }

    float mean = sum / diff_count;
    float variance = (sum_sq / diff_count) - (mean * mean);

    // 归一化：假设最大方差为10000（经验值）
    float normalized_variance = variance / 10000.0f;
    if (normalized_variance > 1.0f) {
        normalized_variance = 1.0f;
    }

    return normalized_variance;
}

/**
  * @brief  计算过零规律性（正弦波特征）
  * @param  buffer: ADC数据缓冲区
  * @param  size: 缓冲区大小
  * @param  mid_val: 信号中值
  * @return 过零规律性（0.0-1.0），越大表示过零点越规律
  * @note   正弦波有过零规律性，方波和三角波可能也有但不如正弦波规律
  */
static float CalculateZeroCrossRegularity(uint16_t buffer[], uint32_t size, float mid_val)
{
    if (size < 10) {
        return 0.0f;
    }

    // 简单过零检测（不考虑迟滞）
    uint32_t zero_crossings = 0;
    float prev_sample = (float)buffer[0] - mid_val;

    for (uint32_t i = 1; i < size; i++) {
        float sample = (float)buffer[i] - mid_val;
        if ((prev_sample < 0.0f && sample >= 0.0f) ||
            (prev_sample >= 0.0f && sample < 0.0f)) {
            zero_crossings++;
        }
        prev_sample = sample;
    }

    // 如果过零点太少，无法评估规律性
    if (zero_crossings < 3) {
        return 0.0f;
    }

    // 简化：返回过零点数量的归一化值（经验公式）
    float expected_crossings = (float)size / 20.0f;  // 假设每20个样本一个过零
    float ratio = (float)zero_crossings / expected_crossings;

    if (ratio > 2.0f) ratio = 2.0f;
    if (ratio < 0.5f) ratio = 0.5f;

    // 映射到0-1范围：1.0表示完美匹配，0.0表示严重偏离
    float regularity = 1.0f - fabsf(ratio - 1.0f);

    return regularity;
}

/**
  * @brief  两级波形识别
  * @param  buffer: ADC数据缓冲区
  * @param  size: 缓冲区大小
  * @param  mid_val: 信号中值
  * @param  rms: RMS值
  * @param  vpp: 峰峰值（ADC码）
  * @return WaveformInfo_t结构体，包含波形类型和置信度
  */
static float ADC_Clamp01(float value)
{
    if (value < 0.0f) {
        return 0.0f;
    }
    if (value > 1.0f) {
        return 1.0f;
    }
    return value;
}

static float ADC_ScoreNear(float value, float center, float width)
{
    if (width <= 0.0f) {
        return 0.0f;
    }
    return ADC_Clamp01(1.0f - (fabsf(value - center) / width));
}

static float ADC_ScoreBelow(float value, float pass, float fail)
{
    if (value <= pass) {
        return 1.0f;
    }
    if ((value >= fail) || (fail <= pass)) {
        return 0.0f;
    }
    return (fail - value) / (fail - pass);
}

static float ADC_ScoreAbove(float value, float pass, float full)
{
    if (value >= full) {
        return 1.0f;
    }
    if ((value <= pass) || (full <= pass)) {
        return 0.0f;
    }
    return (value - pass) / (full - pass);
}

static float ADC_HarmonicAmplitude(uint16_t buffer[], uint32_t size,
                                   float mid_val, float freq_hz,
                                   uint8_t harmonic)
{
    if ((buffer == NULL) || (size == 0U) || (freq_hz <= 0.0f) ||
        (current_sample_rate <= 0.0f) || (harmonic == 0U)) {
        return 0.0f;
    }

    float harmonic_freq = freq_hz * (float)harmonic;
    if (harmonic_freq >= (current_sample_rate * ADC_CLASS_HARMONIC_MARGIN)) {
        return 0.0f;
    }

    float phase_step = ADC_PHASE_TWO_PI * harmonic_freq / current_sample_rate;
    float sin_step = sinf(phase_step);
    float cos_step = cosf(phase_step);
    float ref_sin = 0.0f;
    float ref_cos = 1.0f;
    float sum_sin = 0.0f;
    float sum_cos = 0.0f;

    for (uint32_t i = 0U; i < size; i++) {
        float sample = (float)buffer[i] - mid_val;
        sum_sin += sample * ref_sin;
        sum_cos += sample * ref_cos;

        float next_sin = (ref_sin * cos_step) + (ref_cos * sin_step);
        float next_cos = (ref_cos * cos_step) - (ref_sin * sin_step);
        ref_sin = next_sin;
        ref_cos = next_cos;
    }

    return 2.0f * sqrtf((sum_sin * sum_sin) + (sum_cos * sum_cos)) / (float)size;
}

static WaveformInfo_t ClassifyWaveform(uint16_t buffer[], uint32_t size, float mid_val,
                                       float rms, float vpp, float trimmed_vpp,
                                       float samples_per_period)
{
    WaveformInfo_t info = {0};

    if (vpp < 10.0f) {
        return info;
    }

    info.K_factor = (vpp > 0.0f) ? (rms / (vpp / 2.0f)) : 0.0f;
    info.flat_top_ratio = CalculateFlatTopRatio(buffer, size, mid_val, vpp);
    info.slope_variance = CalculateSlopeVariance(buffer, size);
    info.zero_cross_regularity = CalculateZeroCrossRegularity(buffer, size, mid_val);

    float trimmed_ratio = (vpp > 0.0f) ? (trimmed_vpp / vpp) : 0.0f;
    float mid_band_ratio = CalculateMidBandRatio(buffer, size, mid_val, vpp);
    float large_step_ratio = CalculateLargeStepRatio(buffer, size, vpp);
    float low_slope_ratio = CalculateLowSlopeRatio(buffer, size, vpp);
    float edge_crest = CalculateDerivativeCrest(buffer, size);
    float cycles_in_frame = 0.0f;
    float h1_amp = 0.0f;
    float h3_ratio = 0.0f;
    float h5_ratio = 0.0f;
    float freq_hz = (samples_per_period > 0.0f) ?
                    (current_sample_rate / samples_per_period) : 0.0f;
    uint8_t harmonic_valid = 0U;
    uint8_t h3_valid = 0U;
    uint8_t h5_valid = 0U;

    if (samples_per_period > 0.0f) {
        cycles_in_frame = (float)size / samples_per_period;
    }

    if ((cycles_in_frame >= ADC_CLASS_MIN_CYCLES) &&
        (samples_per_period >= ADC_CLASS_MIN_SPP)) {
        h1_amp = ADC_HarmonicAmplitude(buffer, size, mid_val, samples_per_period > 0.0f ?
                                       (current_sample_rate / samples_per_period) : 0.0f, 1U);
        if (h1_amp >= ADC_CLASS_MIN_FUND_CODES) {
            if ((freq_hz * 3.0f) < (current_sample_rate * ADC_CLASS_HARMONIC_MAX_RATIO)) {
                float h3_amp = ADC_HarmonicAmplitude(buffer, size, mid_val, freq_hz, 3U);
                h3_ratio = h3_amp / h1_amp;
                h3_valid = 1U;
            }
            if ((freq_hz * 5.0f) < (current_sample_rate * ADC_CLASS_HARMONIC_MAX_RATIO)) {
                float h5_amp = ADC_HarmonicAmplitude(buffer, size, mid_val, freq_hz, 5U);
                h5_ratio = h5_amp / h1_amp;
                h5_valid = 1U;
            }
            harmonic_valid = (h3_valid != 0U) || (h5_valid != 0U);
        }
    }

    float sine_harmonic_score = 0.50f;
    float triangle_harmonic_score = 0.50f;
    float square_harmonic_score = 0.50f;
    if (harmonic_valid != 0U) {
        if ((h3_valid != 0U) && (h5_valid != 0U)) {
            sine_harmonic_score =
                (0.70f * ADC_ScoreBelow(h3_ratio, 0.04f, 0.11f)) +
                (0.30f * ADC_ScoreBelow(h5_ratio, 0.04f, 0.12f));
            triangle_harmonic_score =
                (0.75f * ADC_ScoreNear(h3_ratio, 0.11f, 0.08f)) +
                (0.25f * ADC_ScoreBelow(h5_ratio, 0.12f, 0.26f));
            square_harmonic_score =
                (0.70f * ADC_ScoreAbove(h3_ratio, 0.18f, 0.32f)) +
                (0.30f * ADC_ScoreAbove(h5_ratio, 0.10f, 0.22f));
        } else if (h3_valid != 0U) {
            sine_harmonic_score = ADC_ScoreBelow(h3_ratio, 0.04f, 0.11f);
            triangle_harmonic_score = ADC_ScoreNear(h3_ratio, 0.11f, 0.08f);
            square_harmonic_score = ADC_ScoreAbove(h3_ratio, 0.18f, 0.32f);
        } else {
            sine_harmonic_score = ADC_ScoreBelow(h5_ratio, 0.04f, 0.12f);
            triangle_harmonic_score = ADC_ScoreBelow(h5_ratio, 0.12f, 0.26f);
            square_harmonic_score = ADC_ScoreAbove(h5_ratio, 0.10f, 0.22f);
        }
    }

    float sine_score =
        35.0f * ADC_ScoreNear(info.K_factor, 0.707f, 0.12f) +
        35.0f * sine_harmonic_score +
        15.0f * ADC_ScoreNear(mid_band_ratio, 0.27f, 0.18f) +
        10.0f * ADC_ScoreNear(edge_crest, 1.414f, 0.45f) +
         5.0f * ADC_ScoreBelow(trimmed_ratio, 0.99f, 1.04f);

    float triangle_score =
        25.0f * ADC_ScoreNear(info.K_factor, 0.577f, 0.16f) +
        45.0f * triangle_harmonic_score +
        12.0f * ADC_ScoreAbove(mid_band_ratio, 0.24f, 0.39f) +
         8.0f * ADC_ScoreBelow(info.flat_top_ratio, 0.36f, 0.18f) +
        10.0f * ADC_ScoreBelow(edge_crest, 1.28f, 1.75f);

    float square_score =
        30.0f * ADC_ScoreAbove(info.K_factor, 0.78f, 0.92f) +
        35.0f * square_harmonic_score +
        15.0f * ADC_ScoreBelow(mid_band_ratio, 0.18f, 0.05f) +
        10.0f * ADC_ScoreAbove(info.flat_top_ratio, 0.55f, 0.85f) +
        10.0f * ADC_ScoreAbove(edge_crest, 1.75f, 2.60f) +
         5.0f * ADC_ScoreAbove(low_slope_ratio, 0.35f, 0.70f) +
         5.0f * ADC_ScoreAbove(large_step_ratio, 0.02f, 0.08f);

    if ((h3_valid != 0U) && (h3_ratio < 0.06f) &&
        (info.K_factor < 0.80f) && (edge_crest < 1.75f)) {
        if (square_score > 35.0f) {
            square_score = 35.0f;
        }
    }

    if ((h3_valid != 0U) && (h3_ratio > 0.065f) &&
        (h3_ratio < 0.18f) && (edge_crest < 1.45f)) {
        triangle_score += 25.0f;
        sine_score -= 25.0f;
    }

    if ((trimmed_ratio < 0.82f) && (info.K_factor < 0.70f) &&
        (square_score > 30.0f)) {
        square_score = 30.0f;
    }

    if (freq_hz >= ADC_CLASS_SQUARE_HF_HZ) {
        float square_time_score =
            (25.0f * ADC_ScoreBelow(mid_band_ratio, 0.14f, 0.28f)) +
            (20.0f * ADC_ScoreAbove(info.flat_top_ratio, 0.36f, 0.68f)) +
            (20.0f * ADC_ScoreAbove(low_slope_ratio, 0.16f, 0.42f)) +
            (15.0f * ADC_ScoreAbove(large_step_ratio, 0.004f, 0.030f)) +
            (10.0f * ADC_ScoreAbove(edge_crest, 1.25f, 2.10f)) +
            (10.0f * ADC_ScoreAbove(info.K_factor, 0.72f, 0.92f));

        if ((square_time_score >= ADC_CLASS_SQUARE_HF_SCORE) &&
            (mid_band_ratio < 0.30f)) {
            if (square_score < square_time_score) {
                square_score = square_time_score;
            }
            if (square_score < (sine_score + 10.0f)) {
                square_score = sine_score + 10.0f;
            }
            if (square_score < (triangle_score + 6.0f)) {
                square_score = triangle_score + 6.0f;
            }
        }
    }

    float best_score = sine_score;
    float second_score = triangle_score;
    info.wave_type = ADC_WAVE_SINE;

    if (triangle_score > best_score) {
        second_score = best_score;
        best_score = triangle_score;
        info.wave_type = ADC_WAVE_TRIANGLE;
    } else if (triangle_score > second_score) {
        second_score = triangle_score;
    }

    if (square_score > best_score) {
        second_score = best_score;
        best_score = square_score;
        info.wave_type = ADC_WAVE_SQUARE;
    } else if (square_score > second_score) {
        second_score = square_score;
    }

    float confidence = best_score;
    if ((best_score - second_score) < 8.0f) {
        confidence -= 12.0f;
    }
    if (confidence < 55.0f) confidence = 55.0f;
    if (confidence > 100.0f) confidence = 100.0f;
    info.confidence = (uint8_t)confidence;
    return info;

/* Legacy classifier retained for reference only; not compiled. */
#if 0

    // 第一级：K值粗分类
    info.K_factor = (vpp > 0.0f) ? (rms / (vpp / 2.0f)) : 0.0f;

    if (info.K_factor > 0.87f) {
        info.wave_type = 1; // 疑似方波
    } else if (info.K_factor < 0.65f) {
        info.wave_type = 3; // 疑似三角波
    } else {
        info.wave_type = 2; // 疑似正弦波
    }

    // 第二级：辅助特征验证
    info.flat_top_ratio = CalculateFlatTopRatio(buffer, size, mid_val, vpp);
    info.slope_variance = CalculateSlopeVariance(buffer, size);
    info.zero_cross_regularity = CalculateZeroCrossRegularity(buffer, size, mid_val);

    // 特征融合判决
    if (info.wave_type == 1) { // 方波验证
        // 方波应该有高平顶占比，中等过零规律性
        info.confidence = (uint8_t)(info.flat_top_ratio * 70 +
                                   (1.0f - info.slope_variance) * 15 +
                                   info.zero_cross_regularity * 15);

        if (info.flat_top_ratio < 0.2f) { // 平顶占比不足，可能不是方波
            // 可能是失真正弦波或三角波
            if (info.slope_variance < 0.3f) {
                info.wave_type = 3; // 可能是三角波
                info.confidence = 60;
            } else {
                info.wave_type = 2; // 可能是正弦波
                info.confidence = 70;
            }
        }
    } else if (info.wave_type == 3) { // 三角波验证
        // 三角波应该有低斜率方差
        info.confidence = (uint8_t)((1.0f - info.slope_variance) * 80 +
                                   info.zero_cross_regularity * 20);

        if (info.slope_variance > 0.3f) { // 斜率变化太大，可能不是三角波
            if (info.flat_top_ratio > 0.3f) {
                info.wave_type = 1; // 可能是方波
                info.confidence = 65;
            } else {
                info.wave_type = 2; // 可能是正弦波
                info.confidence = 75;
            }
        }
    } else { // 正弦波验证（wave_type == 2）
        // 正弦波应该有中等K因子和较好的过零规律性
        info.confidence = (uint8_t)(info.zero_cross_regularity * 60 +
                                   (1.0f - fabsf(info.K_factor - 0.707f) / 0.707f) * 40);

        // 正弦波的K因子应在0.707附近
        if (fabsf(info.K_factor - 0.707f) > 0.2f) {
            if (info.flat_top_ratio > 0.3f) {
                info.wave_type = 1; // 可能是方波
                info.confidence = 70;
            } else if (info.slope_variance < 0.2f) {
                info.wave_type = 3; // 可能是三角波
                info.confidence = 65;
            }
        }
    }

    // 置信度限制在0-100
    if (info.confidence > 100) info.confidence = 100;

    return info;
#endif
}

static WaveformInfo_t StabilizeWaveformInfo(WaveformInfo_t raw,
                                            float samples_per_period,
                                            float freq_hz)
{
  uint8_t high_freq_mode = ((freq_hz >= ADC_SQUARE_LOCK_FREQ_HZ) ||
                            ((samples_per_period > 0.0f) &&
                             (samples_per_period < ADC_HIGH_FREQ_STABLE_SPP)));

  if (raw.wave_type == ADC_WAVE_UNKNOWN) {
    if ((high_freq_mode != 0U) &&
        (waveform_stable_info.wave_type != ADC_WAVE_UNKNOWN) &&
        (waveform_unknown_hold_count < ADC_SQUARE_HOLD_FRAMES)) {
      waveform_unknown_hold_count++;
      return waveform_stable_info;
    }
    ADC_ResetWaveformStabilizer();
    return raw;
  }

  waveform_unknown_hold_count = 0U;

  if (!high_freq_mode) {
    waveform_stable_info = raw;
    waveform_pending_type = ADC_WAVE_UNKNOWN;
    waveform_pending_count = 0U;
    return raw;
  }

  if (waveform_stable_info.wave_type == ADC_WAVE_UNKNOWN) {
    waveform_stable_info = raw;
    waveform_pending_type = raw.wave_type;
    waveform_pending_count = 1U;
    return waveform_stable_info;
  }

  if (raw.wave_type == waveform_stable_info.wave_type) {
    waveform_stable_info = raw;
    waveform_pending_type = ADC_WAVE_UNKNOWN;
    waveform_pending_count = 0U;
    return waveform_stable_info;
  }

  if (raw.wave_type != waveform_pending_type) {
    waveform_pending_type = raw.wave_type;
    waveform_pending_count = 1U;
  } else if (waveform_pending_count < 255U) {
    waveform_pending_count++;
  }

  uint8_t required_count = 3U;
  if ((raw.confidence >= 90U) &&
      (raw.confidence > (uint8_t)(waveform_stable_info.confidence + 10U))) {
    required_count = 2U;
  }

  if (waveform_pending_count >= required_count) {
    waveform_stable_info = raw;
    waveform_pending_type = ADC_WAVE_UNKNOWN;
    waveform_pending_count = 0U;
  } else if (waveform_stable_info.confidence > 5U) {
    waveform_stable_info.confidence -= 5U;
  }

  return waveform_stable_info;
}

static void ADC_UpdateExternalSignalQuality(float vpp_rough_codes,
                                            float samples_per_period,
                                            float class_freq)
{
  if (adc_auto_gear_enabled == 0U) {
    return;
  }

  ext_vpp_valid = 0U;
  ext_wave_valid = 0U;
  ext_measure_limited = 0U;

  if ((vpp_rough_codes < ADC_WAVE_MIN_VPP_CODES) ||
      (class_freq <= 0.0f) || (samples_per_period <= 0.0f)) {
    global_wave_name = ADC_WaveName(ADC_WAVE_UNKNOWN);
    return;
  }

  float cycles_in_frame = (float)ADC_PROCESS_SIZE / samples_per_period;
  uint8_t enough_cycles = (cycles_in_frame >= ADC_EXT_MIN_OUTPUT_CYCLES);
  uint8_t enough_wave_samples = (samples_per_period >= ADC_EXT_MIN_WAVE_SPP);

  if (enough_cycles != 0U) {
    ext_vpp_valid = 1U;
    if ((enough_wave_samples != 0U) &&
        (wave_info.wave_type != ADC_WAVE_UNKNOWN)) {
      ext_wave_valid = 1U;
    } else {
      global_wave_name = ADC_WaveName(ADC_WAVE_UNKNOWN);
    }
    return;
  }

  ext_measure_limited = 1U;
  global_wave_name = ADC_WaveName(ADC_WAVE_UNKNOWN);
}

static void ADC_UpdateLowFrequencyScanHint(float vpp_rough_codes,
                                           uint16_t cross_count)
{
  (void)vpp_rough_codes;

  if (adc_auto_gear_enabled == 0U) {
    adc_low_freq_scan_request = 0U;
    adc_low_freq_scan_score = 0U;
    return;
  }

  if (current_gear == 5U) {
    adc_low_freq_scan_request = 0U;
    adc_low_freq_scan_score = 0U;
    return;
  }

  if ((freq_adc > 0.0f) && (freq_adc < ADC_EXT_LOW_GEAR_ENTER_HZ)) {
    adc_low_freq_scan_request = 1U;
    adc_low_freq_scan_score = ADC_LOW_SCAN_DETECT_FRAMES;
    return;
  }

  if ((current_gear >= 3U) &&
      (freq_final > 20000.0f) &&
      (high_freq_hint == 0U) &&
      (cross_count < 2U)) {
    if (adc_low_freq_scan_score < 255U) {
      adc_low_freq_scan_score++;
    }
    if (adc_low_freq_scan_score >= ADC_LOW_SCAN_DETECT_FRAMES) {
      adc_low_freq_scan_request = 1U;
    }
  } else if ((freq_adc > ADC_LOW_SCAN_RELEASE_HZ) ||
             (high_freq_hint != 0U)) {
    adc_low_freq_scan_request = 0U;
    adc_low_freq_scan_score = 0U;
  } else if (adc_low_freq_scan_score > 0U) {
    adc_low_freq_scan_score--;
  }
}

/* Build the DAC reference phase for the first sample in a queued ADC frame.
 * The frame_start_sample counter is advanced by DMA sample count, not by ISR
 * wall time, which keeps phase stable during serial output and other interrupts.
 */
static uint8_t ADC_GetFramePhaseReference(uint32_t frame_start_sample,
                                          float *phase_start_rad,
                                          float *phase_step_rad)
{
  float freq_hz = adc_phase_freq_hz;
  if (freq_hz <= 0.0f) {
    freq_hz = DAC_GetActualFrequencyHz();
  }

  if ((phase_start_rad == NULL) || (phase_step_rad == NULL) ||
      (freq_hz <= 0.0f) || (current_sample_rate <= 0.0f)) {
    return 0U;
  }

  float phase_step = ADC_PHASE_TWO_PI * freq_hz / current_sample_rate;

  *phase_start_rad = ADC_WrapRadians(adc_phase_origin_rad +
                                     (phase_step * (float)frame_start_sample));
  *phase_step_rad = phase_step;
  return 1U;
}

/* Synchronous phase detector.
 * Fits sample ~= A*sin(ref) + B*cos(ref) with a two-term least-squares solve.
 * This works even when the frame does not contain an integer number of periods.
 */
static void ADC_UpdatePhaseEstimate(uint16_t *buffer, uint32_t size, float mid_val,
                                    float vpp_codes, float phase_start_rad,
                                    float phase_step_rad, uint8_t phase_ref_valid)
{
  if ((buffer == NULL) || (size < 16U) || (phase_ref_valid == 0U) ||
      (vpp_codes < ADC_PHASE_MIN_VPP_CODES)) {
    global_phase_quality = 0.0f;
    global_phase_valid = 0U;
    return;
  }

  float sin_step = sinf(phase_step_rad);
  float cos_step = cosf(phase_step_rad);
  float ref_sin = sinf(phase_start_rad);
  float ref_cos = cosf(phase_start_rad);
  float sum_sin = 0.0f;
  float sum_cos = 0.0f;
  float sum_sin_sin = 0.0f;
  float sum_cos_cos = 0.0f;
  float sum_sin_cos = 0.0f;
  float sum_sample_sq = 0.0f;

  for (uint32_t i = 0U; i < size; i++) {
    float sample = (float)buffer[i] - mid_val;
    sum_sin += sample * ref_sin;
    sum_cos += sample * ref_cos;
    sum_sample_sq += sample * sample;
    sum_sin_sin += ref_sin * ref_sin;
    sum_cos_cos += ref_cos * ref_cos;
    sum_sin_cos += ref_sin * ref_cos;

    float next_sin = (ref_sin * cos_step) + (ref_cos * sin_step);
    float next_cos = (ref_cos * cos_step) - (ref_sin * sin_step);
    ref_sin = next_sin;
    ref_cos = next_cos;
  }

  float determinant = (sum_sin_sin * sum_cos_cos) - (sum_sin_cos * sum_sin_cos);
  if ((fabsf(sum_sin) + fabsf(sum_cos)) < 1.0e-3f ||
      fabsf(determinant) < 1.0e-6f ||
      sum_sample_sq < 1.0e-3f) {
    global_phase_quality = 0.0f;
    global_phase_valid = 0U;
    return;
  }

  float sine_coeff = ((sum_sin * sum_cos_cos) - (sum_cos * sum_sin_cos)) / determinant;
  float cosine_coeff = ((sum_cos * sum_sin_sin) - (sum_sin * sum_sin_cos)) / determinant;
  float fit_peak_codes = sqrtf((sine_coeff * sine_coeff) + (cosine_coeff * cosine_coeff));
  float fit_to_vpp = (vpp_codes > 0.0f) ? (fit_peak_codes / vpp_codes) : 0.0f;
  float fit_power = (sine_coeff * sum_sin) + (cosine_coeff * sum_cos);
  float coherence = fit_power / sum_sample_sq;
  if (coherence < 0.0f) {
    coherence = 0.0f;
  } else if (coherence > 1.0f) {
    coherence = 1.0f;
  }

  if ((fit_peak_codes < ADC_PHASE_MIN_FIT_PEAK_CODES) ||
      (fit_to_vpp < ADC_PHASE_MIN_FIT_TO_VPP) ||
      (coherence < ADC_PHASE_MIN_COHERENCE)) {
    global_phase_quality = coherence;
    global_phase_valid = 0U;
    return;
  }

  global_phase_deg = ADC_WrapDegrees(atan2f(cosine_coeff, sine_coeff) * ADC_PHASE_RAD_TO_DEG);
  global_phase_quality = coherence;
  global_phase_valid = 1U;
}

static void Process_ADC_Frame(uint16_t *buffer, uint32_t size,
                              float phase_start_rad, float phase_step_rad,
                              uint8_t phase_ref_valid)
{
  if ((buffer == NULL) || (size < 16U)) {
    ADC_ResetFrameOutputs();
    return;
  }

  ADC_FrameStats_t stats = ADC_CalculateFrameStats(buffer, size);
  float mid_val = stats.mid;
  float rms_val = stats.rms;
  float vpp_rough_codes = stats.rough_vpp;
  float vpp_codes = stats.robust_vpp;

  global_vpp = vpp_codes * VREF / 4095.0f;
  ADC_UpdatePhaseEstimate(buffer, size, mid_val, vpp_codes,
                          phase_start_rad, phase_step_rad, phase_ref_valid);

  high_freq_hint = 0U;
  if ((vpp_rough_codes > 50.0f) &&
      (stats.max_diff > (vpp_rough_codes * 0.3f))) {
    high_freq_hint = 1U;
  }

  float hys = vpp_codes * 0.025f;
  if (hys < 4.0f) {
    hys = 4.0f;
  }
  if (vpp_codes > 0.0f) {
    float hys_max = vpp_codes * 0.15f;
    if (hys > hys_max) {
      hys = hys_max;
    }
  }

  freq_adc = 0.0f;
  global_freq = 0.0f;

  enum { MAX_CROSSINGS_LOCAL = 160 };
  float cross_times[MAX_CROSSINGS_LOCAL];
  uint16_t cross_count = 0U;
  uint8_t state = 0U;
  float last_low_sample = -1.0f;
  float last_high_sample = -1.0f;

  for (uint32_t i = 0U; i < size; i++) {
    float sample = (float)buffer[i];

    if (sample < (mid_val - hys)) {
      if ((state == 2U) && (last_high_sample >= 0.0f) &&
          (cross_count < MAX_CROSSINGS_LOCAL)) {
        float high_val = (float)buffer[(uint32_t)last_high_sample];
        float low_val = sample;
        float denominator = low_val - high_val;
        if (fabsf(denominator) > 1e-6f) {
          float fraction = (mid_val - high_val) / denominator;
          cross_times[cross_count++] =
              last_high_sample + fraction * ((float)i - last_high_sample);
        }
        last_high_sample = -1.0f;
      }
      state = 1U;
      last_low_sample = (float)i;
    } else if (sample > (mid_val + hys)) {
      if ((state == 1U) && (last_low_sample >= 0.0f) &&
          (cross_count < MAX_CROSSINGS_LOCAL)) {
        float low_val = (float)buffer[(uint32_t)last_low_sample];
        float high_val = sample;
        float denominator = high_val - low_val;
        if (fabsf(denominator) > 1e-6f) {
          float fraction = (mid_val - low_val) / denominator;
          cross_times[cross_count++] =
              last_low_sample + fraction * ((float)i - last_low_sample);
        }
        last_low_sample = -1.0f;
      }
      state = 2U;
      last_high_sample = (float)i;
    } else if (state == 0U) {
      state = 3U;
    }
  }

  const float min_half_period_samples = 2.0f;
  const float max_half_period_samples = (float)size * 0.5f;

  if (cross_count >= 4U) {
    float full_period_sum = 0.0f;
    uint16_t full_period_cnt = 0U;

    for (uint16_t i = 2U; i < cross_count; i += 2U) {
      float full_period = cross_times[i] - cross_times[i - 2U];
      if ((full_period > (min_half_period_samples * 2.0f)) &&
          (full_period < (max_half_period_samples * 2.0f))) {
        full_period_sum += full_period;
        full_period_cnt++;
      }
    }

    float half_period_sum = 0.0f;
    uint16_t half_period_cnt = 0U;
    for (uint16_t i = 1U; i < cross_count; i++) {
      float half_period = cross_times[i] - cross_times[i - 1U];
      if ((half_period > min_half_period_samples) &&
          (half_period < max_half_period_samples)) {
        half_period_sum += half_period;
        half_period_cnt++;
      }
    }

    if (full_period_cnt >= 2U) {
      float avg_period = full_period_sum / (float)full_period_cnt;
      freq_adc = current_sample_rate / avg_period;
      global_freq = freq_adc;
    } else if (half_period_cnt >= 4U) {
      float avg_half_period = half_period_sum / (float)half_period_cnt;
      freq_adc = current_sample_rate / (avg_half_period * 2.0f);
      global_freq = freq_adc;
    }
  } else if (cross_count >= 2U) {
    float total_time = cross_times[cross_count - 1U] - cross_times[0];
    if (total_time > (min_half_period_samples * (float)(cross_count - 1U))) {
      float avg_half_period = total_time / (float)(cross_count - 1U);
      freq_adc = current_sample_rate / (avg_half_period * 2.0f);
      global_freq = freq_adc;
    }
  }

  ADC_UpdateLowFrequencyScanHint(vpp_rough_codes, cross_count);

  float class_freq = freq_adc;
  float class_tim2_freq = 0.0f;
  if (TIM2_IC_IsValid()) {
    class_tim2_freq = (float)TIM2_IC_GetFreqHz();
  }
  if (class_tim2_freq >= ADC_TIM2_HIGH_PRIORITY_HZ) {
    class_freq = class_tim2_freq;
  } else if ((class_freq <= 0.0f) && (class_tim2_freq > 0.0f)) {
    class_freq = class_tim2_freq;
  }
  float samples_per_period = (class_freq > 0.0f) ? (current_sample_rate / class_freq) : 0.0f;

  if (vpp_rough_codes >= ADC_WAVE_MIN_VPP_CODES) {
    wave_info = ClassifyWaveform(buffer, size, mid_val, rms_val, vpp_rough_codes,
                                 vpp_codes, samples_per_period);
  } else {
    ADC_ResetWaveInfo();
  }

  wave_info = StabilizeWaveformInfo(wave_info, samples_per_period, class_freq);
  global_wave_name = ADC_WaveName(wave_info.wave_type);

  float display_vpp_codes = vpp_codes;
  if ((adc_auto_gear_enabled != 0U) &&
      (wave_info.wave_type == ADC_WAVE_TRIANGLE) &&
      (vpp_codes > 0.0f)) {
    float triangle_vpp_codes = vpp_codes / ADC_TRIANGLE_TRIMMED_VPP_RATIO;
    if (triangle_vpp_codes < vpp_rough_codes) {
      triangle_vpp_codes = vpp_rough_codes;
    }
    if (triangle_vpp_codes > (vpp_rough_codes * 1.08f)) {
      triangle_vpp_codes = vpp_rough_codes * 1.08f;
    }
    display_vpp_codes = triangle_vpp_codes;
  }
  global_vpp = display_vpp_codes * VREF / 4095.0f;
  ADC_UpdateExternalSignalQuality(vpp_rough_codes, samples_per_period, class_freq);

  static uint32_t last_print_time = 0U;
  if (adc_debug_enabled && ((HAL_GetTick() - last_print_time) >= 500U)) {
    printf("[Wave:%s C:%u] Fadc=%7.2fHz Vpp=%4.3fV Gear=%u\r\n",
           global_wave_name, wave_info.confidence, freq_adc, global_vpp,
           current_gear);
    last_print_time = HAL_GetTick();
  }
}

/* Legacy full-buffer processor retained for reference only; not compiled. */
#if 0
static void Process_ADC_Signal(void)
{
  uint32_t sum = 0;
  uint16_t max_val = 0;
  uint16_t min_val = 4095;

  // ---------------------------------------------------------
  // 1) 先求均值、最大值、最小值
  // ---------------------------------------------------------
  for (int i = 0; i < ADC_BUF_SIZE; i++) {
    sum += adc_buf[i];
    if (adc_buf[i] > max_val) max_val = adc_buf[i];
    if (adc_buf[i] < min_val) min_val = adc_buf[i];
  }
  float mid_val = (float)sum / ADC_BUF_SIZE;

  const char *wave_name = "Unknown";  // 用于串口打印的波形名称

  // ---------------------------------------------------------
  // 2) 求 RMS 和信号变化率（用于高频检测）
  // ---------------------------------------------------------
  float sum_sq = 0.0f;
  float max_diff = 0.0f;
  float prev_sample = (float)adc_buf[0] - mid_val;

  for (int i = 0; i < ADC_BUF_SIZE; i++) {
    float normalized = (float)adc_buf[i] - mid_val;
    sum_sq += normalized * normalized;

    // 计算相邻样本变化率（用于高频检测）
    if (i > 0) {
      float diff = fabsf(normalized - prev_sample);
      if (diff > max_diff) {
        max_diff = diff;
      }
    }
    prev_sample = normalized;
  }
  float rms_val = sqrtf(sum_sq / ADC_BUF_SIZE);

  // ---------------------------------------------------------
  // 3) 计算粗略Vpp（用于高频检测和波形识别）
  // ---------------------------------------------------------
  float vpp_rough_codes = (float)(max_val - min_val);

  // 高频提示：如果信号变化率大但频率测量为0，可能采样率不足
  high_freq_hint = 0;
  if ((max_diff > (vpp_rough_codes * 0.3f)) && (vpp_rough_codes > 50.0f)) {
    // 变化率超过Vpp的30%且信号幅度足够，可能为高频信号
    high_freq_hint = 1;
  }

  // ---------------------------------------------------------
  // 4) 两级波形识别
  // ---------------------------------------------------------
  // 使用粗略Vpp进行波形识别（不依赖精确Vpp）
  if (vpp_rough_codes > 8.0f) {
    // 调用两级波形识别算法
    wave_info = ClassifyWaveform(adc_buf, ADC_BUF_SIZE, mid_val, rms_val, vpp_rough_codes);

    // 根据识别结果更新波形名称
    switch (wave_info.wave_type) {
      case 1: // 方波
        wave_name = "Square  ";
        global_wave_name = "Square";
        break;
      case 2: // 正弦波
        wave_name = "Sine    ";
        global_wave_name = "Sine";
        break;
      case 3: // 三角波
        wave_name = "Triangle";
        global_wave_name = "Triangle";
        break;
      default:
        wave_name = "Unknown ";
        global_wave_name = "Unknown";
        break;
    }
  } else {
    // 信号太小，无法识别
    wave_name = "Unknown ";
    global_wave_name = "Unknown";
    wave_info.wave_type = 0;
    wave_info.confidence = 0;
  }

  // 稳健Vpp计算（不依赖波形识别）
  float vpp_codes = CalculateVpp_Robust(adc_buf, ADC_BUF_SIZE);

  if (vpp_codes < 0.0f) {
    vpp_codes = 0.0f;
  }

  // global_vpp 转换为电压值
  global_vpp = vpp_codes * VREF / 4095.0f;

  // ---------------------------------------------------------
  // 5) 改进迟滞门限：平衡高低频需求
  // ---------------------------------------------------------
  float hys = vpp_codes * 0.025f;  // Vpp的2.5%作为迟滞阈值，比原方案略小但更鲁棒

  if (hys < 4.0f) {
    hys = 4.0f;      // 最小4个ADC码，保证低频抗噪声能力
  }

  if (vpp_codes > 0.0f) {
    float hys_max = vpp_codes * 0.15f;  // 最大不超过Vpp的15%
    if (hys > hys_max) {
      hys = hys_max;
    }
  }

  // ---------------------------------------------------------
  // 6) 频率测量：改进过零检测算法
  // ---------------------------------------------------------
  freq_adc = 0.0f;
  global_freq = 0.0f;  // 兼容性保留

  // 频率测量：使用改进过零检测，适合全频段
  #define MIN_PERIOD_SAMPLES 2.0f  // 最小周期样本数（防止除零）
  #define MAX_PERIOD_SAMPLES (ADC_BUF_SIZE / 2.0f)  // 最大周期样本数（至少2个周期）
  #define MAX_CROSSINGS 100
  float cross_times[MAX_CROSSINGS];  // 存储过零点时间
  uint16_t cross_count = 0;

  // 状态机过零检测：更鲁棒，适合高低频
  // 状态：0=初始/不确定, 1=低区(<mid_val-hys), 2=高区(>mid_val+hys), 3=中间区
  uint8_t state = 0;
  float last_low_sample = -1.0f;  // 最后一个低区样本索引
  float last_high_sample = -1.0f; // 最后一个高区样本索引

  for (int i = 0; i < ADC_BUF_SIZE; i++) {
    float sample = (float)adc_buf[i];

    if (sample < mid_val - hys) {
      // 在低区
      if (state == 2) {  // 之前在高区 -> 检测到下降过零
        // 在高区和低区之间插值找到过mid_val的点
        if (last_high_sample >= 0.0f && cross_count < MAX_CROSSINGS) {
          // 线性插值：找到从高到低穿过mid_val的点
          float high_val = (float)adc_buf[(int)last_high_sample];
          float low_val = sample;
          float denominator = low_val - high_val;
          if (fabsf(denominator) > 1e-6f) {
            float fraction = (mid_val - high_val) / denominator;
            float cross_time = last_high_sample + fraction * (i - last_high_sample);
            cross_times[cross_count++] = cross_time;
          }
          last_high_sample = -1.0f;
        }
      }
      state = 1;
      last_low_sample = (float)i;
    }
    else if (sample > mid_val + hys) {
      // 在高区
      if (state == 1) {  // 之前在低区 -> 检测到上升过零
        // 在低区和高区之间插值找到过mid_val的点
        if (last_low_sample >= 0.0f && cross_count < MAX_CROSSINGS) {
          // 线性插值：找到从低到高穿过mid_val的点
          float low_val = (float)adc_buf[(int)last_low_sample];
          float high_val = sample;
          float denominator = high_val - low_val;
          if (fabsf(denominator) > 1e-6f) {
            float fraction = (mid_val - low_val) / denominator;
            float cross_time = last_low_sample + fraction * (i - last_low_sample);
            cross_times[cross_count++] = cross_time;
          }
          last_low_sample = -1.0f;
        }
      }
      state = 2;
      last_high_sample = (float)i;
    }
    else {
      // 在中间区（迟滞带内）
      if (state == 0) {
        state = 3;  // 进入中间区
      }
    }
  }

  // 频率计算：多种方法提高鲁棒性
  if (cross_count >= 4) {  // 至少有2个完整周期
    // 方法1：使用完整周期（每两个过零点）
    float full_period_sum = 0.0f;
    uint16_t full_period_cnt = 0;
    for (int i = 2; i < cross_count; i += 2) {
      float full_period = cross_times[i] - cross_times[i-2];
      if (full_period > MIN_PERIOD_SAMPLES * 2.0f && full_period < MAX_PERIOD_SAMPLES * 2.0f) {
        full_period_sum += full_period;
        full_period_cnt++;
      }
    }

    // 方法2：使用所有相邻过零点间隔（半个周期）
    float half_period_sum = 0.0f;
    uint16_t half_period_cnt = 0;
    for (int i = 1; i < cross_count; i++) {
      float half_period = cross_times[i] - cross_times[i-1];
      if (half_period > MIN_PERIOD_SAMPLES && half_period < MAX_PERIOD_SAMPLES) {
        half_period_sum += half_period;
        half_period_cnt++;
      }
    }

    // 优先使用完整周期结果
    if (full_period_cnt >= 2) {
      float avg_period = full_period_sum / full_period_cnt;
      freq_adc = current_sample_rate / avg_period;
      global_freq = freq_adc;  // 兼容性保留
    }
    else if (half_period_cnt >= 4) {
      float avg_half_period = half_period_sum / half_period_cnt;
      freq_adc = current_sample_rate / (avg_half_period * 2.0f);
      global_freq = freq_adc;  // 兼容性保留
    }
  }
  else if (cross_count >= 2) {
    // 过零点较少（可能低频或信号不完整）
    // 直接计算总时间除以周期数
    float total_time = cross_times[cross_count-1] - cross_times[0];
    if (total_time > MIN_PERIOD_SAMPLES * (cross_count - 1)) {
      float avg_half_period = total_time / (cross_count - 1);
      freq_adc = current_sample_rate / (avg_half_period * 2.0f);
      global_freq = freq_adc;  // 兼容性保留
    }
  }

  // 备选方案：如果过零检测失败但信号幅度足够，尝试使用输入捕获频率
  // （这会在main.c中处理）

  // ---------------------------------------------------------
  // 7) 串口打印先保持原样
  // ---------------------------------------------------------
  static uint32_t last_print_time = 0;
  if (HAL_GetTick() - last_print_time >= 500U) {
    printf("[Wave: %s] -> Freq = %7.2f Hz, Vpp = %4.3f V\r\n",
           wave_name, global_freq, global_vpp);
    last_print_time = HAL_GetTick();
  }
}

/**
  * @brief  更新频率源选择策略
  * @note   根据freq_adc和freq_tim2的值选择最佳频率源
  *         - 20kHz以上强制使用TIM2
  *         - 5-20kHz混合模式
  *         - 5kHz以下使用ADC
  */
static void UpdateFrequencySource(void)
{
  // 获取TIM2频率（如果有效）
  if (TIM2_IC_IsValid()) {
    freq_tim2 = (float)TIM2_IC_GetFreqHz();
  } else {
    freq_tim2 = 0.0f;
  }

  // 高频强制TIM2策略
  if (freq_adc > 20000.0f) {
    current_freq_source = FREQ_SOURCE_TIM2;
    freq_final = freq_tim2;
  }
  // 中频混合模式
  else if (freq_adc > 5000.0f && freq_tim2 > 0.0f) {
    // 混合模式加权平均
    float weight_adc = 1.0f - (freq_adc - 5000.0f) / 15000.0f;
    float weight_tim2 = 1.0f - weight_adc;
    freq_final = freq_adc * weight_adc + freq_tim2 * weight_tim2;
    current_freq_source = FREQ_SOURCE_HYBRID;
  }
  // 低频使用ADC
  else {
    current_freq_source = FREQ_SOURCE_ADC;
    freq_final = freq_adc;
  }

  // 稳定频率低通滤波
  static float freq_filtered = 0.0f;
  float alpha = (freq_final > 1000.0f) ? 0.7f : 0.3f; // 高频时滤波更快
  freq_filtered = alpha * freq_final + (1.0f - alpha) * freq_filtered;
  freq_stable = freq_filtered;
}

/**
  * @brief  增强自动换挡状态机
  * @note   包含迟滞区、最小驻留时间、高频锁挡和换挡后脏帧丢弃功能
  * @param  current_freq: 当前稳定频率（freq_stable）
  * @param  current_vpp: 当前Vpp值（global_vpp）
  * @param  timestamp: 当前时间戳（HAL_GetTick()）
  * @return 目标档位（1-4），0表示保持当前档位
  */
#endif

static void UpdateFrequencySource_Robust(void)
{
  static float last_valid_freq = 0.0f;
  static FreqSource_t last_valid_source = FREQ_SOURCE_ADC;
  static uint32_t last_valid_tick = 0U;
  static float freq_filtered = 0.0f;
  uint32_t now_tick = HAL_GetTick();

  if (adc_freq_source_reset_request != 0U) {
    last_valid_freq = 0.0f;
    last_valid_source = FREQ_SOURCE_ADC;
    last_valid_tick = 0U;
    freq_filtered = 0.0f;
    adc_freq_source_reset_request = 0U;
  }

  if (TIM2_IC_IsValid()) {
    freq_tim2 = (float)TIM2_IC_GetFreqHz();
  } else {
    freq_tim2 = 0.0f;
  }

  uint8_t tim2_valid = ((freq_tim2 >= ADC_FREQ_MIN_VALID_HZ) &&
                        (freq_tim2 <= ADC_EXT_FREQ_MAX_HZ));
  uint8_t adc_valid = ((freq_adc >= ADC_FREQ_MIN_VALID_HZ) &&
                       (freq_adc <= ADC_EXT_FREQ_MAX_HZ));
  if ((adc_auto_gear_enabled != 0U) &&
      ((freq_tim2 < ADC_TIM2_LOW_PRIORITY_HZ) ||
       (adc_low_freq_scan_request != 0U))) {
    tim2_valid = 0U;
  }
  uint8_t have_valid_freq = 1U;

  if (tim2_valid && ((!adc_valid) || (freq_tim2 >= ADC_TIM2_HIGH_PRIORITY_HZ))) {
    current_freq_source = FREQ_SOURCE_TIM2;
    freq_final = freq_tim2;
  } else if (tim2_valid && adc_valid) {
    float rel = fabsf(freq_adc - freq_tim2) / freq_tim2;
    if (rel < 0.08f) {
      current_freq_source = FREQ_SOURCE_HYBRID;
      freq_final = (freq_adc * 0.35f) + (freq_tim2 * 0.65f);
    } else {
      current_freq_source = FREQ_SOURCE_TIM2;
      freq_final = freq_tim2;
    }
  } else if (adc_valid) {
    current_freq_source = FREQ_SOURCE_ADC;
    freq_final = freq_adc;
  } else {
    have_valid_freq = 0U;
  }

  if (have_valid_freq != 0U) {
    last_valid_freq = freq_final;
    last_valid_source = current_freq_source;
    last_valid_tick = now_tick;
  } else if ((adc_low_freq_scan_request == 0U) &&
             (last_valid_freq >= ADC_FREQ_MIN_VALID_HZ) &&
             ((now_tick - last_valid_tick) <= ADC_FREQ_HOLD_MS)) {
    current_freq_source = last_valid_source;
    freq_final = last_valid_freq;
  } else {
    current_freq_source = FREQ_SOURCE_ADC;
    freq_final = 0.0f;
  }

  if (adc_auto_gear_enabled != 0U) {
    ext_freq_valid = ((freq_final >= ADC_EXT_FREQ_MIN_HZ) &&
                      (freq_final <= ADC_EXT_FREQ_MAX_HZ)) ? 1U : 0U;
  }

  float final_samples_per_period =
      (freq_final > 0.0f) ? (current_sample_rate / freq_final) : 0.0f;

  if ((freq_final > 0.0f) &&
      (final_samples_per_period < ADC_EXT_MIN_WAVE_SPP)) {
    ADC_ResetWaveInfo();
    if (adc_auto_gear_enabled != 0U) {
      ext_wave_valid = 0U;
      ext_measure_limited = 1U;
      global_wave_name = ADC_WaveName(ADC_WAVE_UNKNOWN);
    }
  } else if ((freq_final > 0.0f) &&
             (final_samples_per_period < ADC_WAVE_GOOD_SAMPLES_PERIOD) &&
             (wave_info.confidence > 70U)) {
    wave_info.confidence = 70U;
  }

  float alpha = (freq_final > 1000.0f) ? 0.7f : 0.3f;
  if ((adc_low_freq_scan_request != 0U) && (freq_final <= 0.0f)) {
    freq_filtered = 0.0f;
  }
  freq_filtered = alpha * freq_final + (1.0f - alpha) * freq_filtered;
  freq_stable = freq_filtered;
}

static uint8_t UpdateGearState(float current_freq, float current_vpp, uint32_t timestamp)
{
  // 静态变量用于状态保持
  static uint32_t last_gear_change_time = 0;
  static uint8_t dirty_frame_count = 0;

  if (adc_low_freq_scan_request != 0U) {
    uint8_t scan_target = gear_state.current_gear;
    if (gear_state.current_gear == 4U) {
      scan_target = 3U;
    } else if (gear_state.current_gear == 3U) {
      scan_target = 2U;
    } else if (gear_state.current_gear == 2U) {
      scan_target = 1U;
    } else if (gear_state.current_gear == 1U) {
      scan_target = 5U;
    } else {
      adc_low_freq_scan_request = 0U;
      adc_low_freq_scan_score = 0U;
    }

    if (scan_target != gear_state.current_gear) {
      gear_state.current_gear = scan_target;
      gear_state.pending_gear = scan_target;
      gear_state.debounce_count = 0U;
      gear_state.gear_start_time = timestamp;
      gear_state.gear_locked = 0U;
      last_gear_change_time = timestamp;
      dirty_frame_count = 1U;
      return scan_target;
    }
  }

  // 如果还在脏帧丢弃期内，保持当前档位
  if (dirty_frame_count > 0) {
    dirty_frame_count--;
    return 0; // 保持当前档位
  }

  // 检查最小驻留时间（50ms）
  if ((timestamp - last_gear_change_time) < 50U) {
    return 0; // 驻留时间内不允许换挡
  }

  // 高频锁挡：>10kHz时锁定在档位4（250kS/s）
  if (current_freq > 20000.0f && gear_state.current_gear == 4) {
    gear_state.gear_locked = 1;
    return 0; // 锁定档位
  } else {
    gear_state.gear_locked = 0;
  }

  // 迟滞区换挡决策
  uint8_t target_gear = gear_state.current_gear;

  // 各档位频率范围（带迟滞）
  // 档位1: 20kS/s (<300Hz降档, <800Hz升档)
  // 档位2: 100kS/s (<1kHz降档, <3kHz升档)
  // 档位3: 200kS/s (<8kHz降档, <15kHz升档)
  // 档位4: 250kS/s (<15kHz降档, >15kHz升档)

  // 迟滞阈值（从gear_state结构获取，用于调试或未来扩展）
  // float up_threshold = gear_state.freq_hysteresis_high;
  // float down_threshold = gear_state.freq_hysteresis_low;

  // 当前频率无效时，基于Vpp和hint决定
  if (current_freq <= 0.0f) {
    if (high_freq_hint && (current_vpp > 0.05f)) {
      target_gear = 4;
    } else if (gear_state.current_gear == 4) {
      target_gear = 3;
    } else if (gear_state.current_gear == 3) {
      target_gear = 2;
    } else if (gear_state.current_gear == 2) {
      target_gear = 1;
    } else if (gear_state.current_gear == 1) {
      target_gear = 5;
    } else if (gear_state.current_gear == 5) {
      target_gear = 5;
    }
  } else {
    // 正常频率决策
    switch (gear_state.current_gear) {
      case 5: // 5kS/s
        if (current_freq > ADC_EXT_LOW_GEAR_EXIT_HZ) {
          target_gear = 1;
        }
        break;
      case 1: // 20kS/s
        if (current_freq < ADC_EXT_LOW_GEAR_ENTER_HZ) {
          target_gear = 5;
        } else if (current_freq > 800.0f) {
          target_gear = 2;
        }
        break;
      case 2: // 100kS/s
        if (current_freq < 300.0f) { // 降档阈值（迟滞区下界）
          target_gear = 1;
        } else if (current_freq > 2500.0f) { // 升档阈值（迟滞区上界）
          target_gear = 3;
        }
        break;
      case 3: // 500kS/s
        if (current_freq < 1000.0f) { // 降档阈值
          target_gear = 2;
        } else if (current_freq > 20000.0f) { // 升档阈值
          target_gear = 4;
        }
        break;
      case 4: // 1MS/s
        if (current_freq < 12000.0f) { // 降档阈值
          target_gear = 3;
        }
        // >10kHz时已通过gear_locked锁定
        break;
      default:
        target_gear = 2; // 异常情况回退到100k
        break;
    }
  }

  // 防抖逻辑：连续5帧一致才确认换挡
  if ((current_freq > 20000.0f) && (gear_state.current_gear != 4U)) {
    target_gear = 4U;
  } else if ((current_freq < 12000.0f) && (current_freq > 0.0f) &&
             (gear_state.current_gear == 4U)) {
    target_gear = 3U;
  }

  if (target_gear == gear_state.pending_gear) {
    gear_state.debounce_count++;
  } else {
    gear_state.pending_gear = target_gear;
    gear_state.debounce_count = 1;
  }

  // 确认换挡条件：防抖计数达标且目标档位与当前不同
  if (gear_state.debounce_count >= 5 &&
      target_gear != gear_state.current_gear &&
      !gear_state.gear_locked) {

    // 更新当前档位
    gear_state.current_gear = target_gear;
    gear_state.gear_start_time = timestamp;
    last_gear_change_time = timestamp;

    // 设置脏帧丢弃计数（丢弃2帧）
    dirty_frame_count = 2;

    // 重置防抖状态
    gear_state.debounce_count = 0;

    return target_gear;
  }

  return 0; // 保持当前档位
}

static void ADC_ApplySampleGear(uint8_t gear)
{
  // 更新全局档位变量
  current_gear = gear;

  // 同步更新换挡状态机中的当前档位
  gear_state.current_gear = gear;
  gear_state.pending_gear = gear;
  gear_state.debounce_count = 0;

  switch (gear)
  {
    case 5:   // 5 kS/s (external low-frequency extension)
      current_sample_rate = ADC_LOW_FREQ_SAMPLE_RATE;
      TIM3->PSC = 0;
      TIM3->ARR = ADC_LOW_FREQ_TIM3_ARR - 1U;
      break;

    case 1:   // 20 kS/s (适合 <300Hz)
      current_sample_rate = 20000.0f;
      TIM3->PSC = 0;
      TIM3->ARR = 4200 - 1;
      break;

    case 2:   // 100 kS/s (适合 300Hz-3kHz)
      current_sample_rate = 100000.0f;
      TIM3->PSC = 0;
      TIM3->ARR = 840 - 1;
      break;

    case 3:   // 500 kS/s (适合 3kHz-20kHz)
      current_sample_rate = 500000.0f;
      TIM3->PSC = 0;
      TIM3->ARR = 168 - 1;
      break;

    case 4:   // 1 MS/s (适合 >20kHz)
      current_sample_rate = ADC_HIGH_FREQ_SAMPLE_RATE;
      TIM3->PSC = 0;
      TIM3->ARR = ADC_HIGH_FREQ_TIM3_ARR - 1U;
      break;

    default:
      current_sample_rate = 100000.0f;
      current_gear = 2;
      gear_state.current_gear = 2;
      gear_state.pending_gear = 2;
      TIM3->PSC = 0;
      TIM3->ARR = 840 - 1;
      break;
  }

  TIM3->EGR = TIM_EGR_UG;
  __HAL_TIM_CLEAR_FLAG(&htim3, TIM_FLAG_UPDATE);
  adc_discard_halves = 2U;
}


static void ADC_QueueHalf(uint8_t half)
{
  uint32_t now = HAL_GetTick();
  uint32_t frame_start_sample = adc_phase_next_sample;
  float phase_start_rad = 0.0f;
  float phase_step_rad = 0.0f;
  uint8_t phase_valid = 0U;

  adc_phase_next_sample += ADC_PROCESS_SIZE;

  if (adc_discard_halves > 0U) {
    adc_discard_halves--;
    return;
  }

  if ((now - adc_last_queue_tick) < ADC_FRAME_QUEUE_INTERVAL_MS) {
    return;
  }

  if (adc_cplt_flag != 0U) {
    adc_dropped_halves++;
    return;
  }

  phase_valid = ADC_GetFramePhaseReference(frame_start_sample,
                                           &phase_start_rad,
                                           &phase_step_rad);
  adc_ready_phase_start_rad = phase_start_rad;
  adc_ready_phase_step_rad = phase_step_rad;
  adc_ready_phase_valid = phase_valid;
  adc_cplt_flag = half;
  adc_last_queue_tick = now;
}

void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef *hadc)
{
  if (hadc->Instance == ADC1) {
    ADC_QueueHalf(1U);
  }
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
  if (hadc->Instance == ADC1) {
    ADC_QueueHalf(2U);
  }
}

void ADC_Measurement_Start(void)
{
  adc_freq_source_reset_request = 1U;
  ADC_ResetExternalSignalFlags();
  ADC_ApplySampleGear(4);   // Start high to avoid aliasing on unknown inputs.
  HAL_TIM_Base_Start(&htim3);
  HAL_ADC_Start_DMA(&hadc1, (uint32_t *)adc_buf, ADC_BUF_SIZE);
}

void ADC_RestartForFilterSweepPoint(void)
{
  HAL_TIM_Base_Stop(&htim3);
  HAL_ADC_Stop_DMA(&hadc1);
  DAC_PreparePhaseSynchronizedStart();

  TIM3->EGR = TIM_EGR_UG;
  __HAL_TIM_SET_COUNTER(&htim3, __HAL_TIM_GET_AUTORELOAD(&htim3));
  __HAL_TIM_CLEAR_FLAG(&htim3, TIM_FLAG_UPDATE);

  HAL_ADC_Start_DMA(&hadc1, (uint32_t *)adc_buf, ADC_BUF_SIZE);

  float phase_freq = DAC_GetActualFrequencyHz();
  float phase_origin = DAC_GetPhaseReferenceOffsetRadians();

  __disable_irq();
  adc_cplt_flag = 0U;
  adc_ready_phase_valid = 0U;
  adc_ready_phase_start_rad = 0.0f;
  adc_ready_phase_step_rad = 0.0f;
  adc_phase_next_sample = 0U;
  adc_phase_origin_rad = phase_origin;
  adc_phase_freq_hz = phase_freq;
  adc_discard_halves = 2U;
  adc_last_queue_tick = HAL_GetTick();
  global_phase_quality = 0.0f;
  global_phase_valid = 0U;
  global_phase_deg = 0.0f;
  DAC_StartPhaseSynchronizedTimer();
  SET_BIT(htim3.Instance->CR1, TIM_CR1_CEN);
  __enable_irq();
}

void ADC_RestartForSignalMode(void)
{
  HAL_TIM_Base_Stop(&htim3);
  HAL_ADC_Stop_DMA(&hadc1);

  ADC_ApplySampleGear(4U);
  __HAL_TIM_SET_COUNTER(&htim3, 0U);
  __HAL_TIM_CLEAR_FLAG(&htim3, TIM_FLAG_UPDATE);

  __disable_irq();
  adc_cplt_flag = 0U;
  adc_ready_phase_valid = 0U;
  adc_ready_phase_start_rad = 0.0f;
  adc_ready_phase_step_rad = 0.0f;
  adc_phase_next_sample = 0U;
  adc_phase_origin_rad = 0.0f;
  adc_phase_freq_hz = 0.0f;
  adc_discard_halves = 2U;
  adc_last_queue_tick = HAL_GetTick();
  freq_adc = 0.0f;
  freq_tim2 = 0.0f;
  freq_final = 0.0f;
  freq_stable = 0.0f;
  global_freq = 0.0f;
  global_vpp = 0.0f;
  adc_freq_source_reset_request = 1U;
  global_phase_quality = 0.0f;
  global_phase_valid = 0U;
  global_phase_deg = 0.0f;
  current_freq_source = FREQ_SOURCE_ADC;
  ADC_ResetWaveInfo();
  ADC_ResetWaveformStabilizer();
  ADC_ResetExternalSignalFlags();
  __enable_irq();

  HAL_ADC_Start_DMA(&hadc1, (uint32_t *)adc_buf, ADC_BUF_SIZE);
  HAL_TIM_Base_Start(&htim3);
}

uint8_t ADC_ProcessIfReady(void)
{
  uint8_t ready_half;
  float phase_start_rad;
  float phase_step_rad;
  uint8_t phase_valid;

  __disable_irq();
  ready_half = adc_cplt_flag;
  phase_start_rad = adc_ready_phase_start_rad;
  phase_step_rad = adc_ready_phase_step_rad;
  phase_valid = adc_ready_phase_valid;
  adc_cplt_flag = 0U;
  __enable_irq();

  if (ready_half == 0U) {
    return 0;
  }

  uint16_t *src = (ready_half == 1U) ? adc_buf : &adc_buf[ADC_PROCESS_SIZE];
  memcpy(adc_proc_buf, src, sizeof(adc_proc_buf));

  // 1) 暂停采样流水线

  // 2) 处理当前这一帧数据
  Process_ADC_Frame(adc_proc_buf, ADC_PROCESS_SIZE,
                    phase_start_rad, phase_step_rad, phase_valid);

  // 2.5) 更新频率源选择
  UpdateFrequencySource_Robust();

  if (adc_auto_gear_enabled) {
    float gear_freq = freq_stable;
    if (freq_final > 0.0f) {
      float denom = (freq_stable > 1.0f) ? freq_stable : freq_final;
      float rel_step = fabsf(freq_final - freq_stable) / denom;
      if ((freq_final < 120.0f) || (rel_step > 0.45f)) {
        gear_freq = freq_final;
      }
    }
    uint8_t target_gear = UpdateGearState(gear_freq, global_vpp, HAL_GetTick());

    if (target_gear != 0) {
      if (ADC_IsValidGear(target_gear)) {
        current_gear = target_gear;
        ADC_ApplySampleGear(target_gear);
      }
    }
  }

  // 5) 清标志并重启采样流水线
  return 1;
}

void ADC_InitMeasurementSystem(void)
{
  ADC_Measurement_Start();
}

void ADC_SetDebugEnabled(uint8_t enabled)
{
  adc_debug_enabled = (enabled != 0U) ? 1U : 0U;
}

void ADC_SetAutoGearEnabled(uint8_t enabled)
{
  adc_auto_gear_enabled = (enabled != 0U) ? 1U : 0U;
}

void ADC_SetSampleGearForFrequency(uint32_t freq_hz)
{
  uint8_t target_gear = ADC_SelectGearForFrequency(freq_hz);
  if (target_gear != current_gear) {
    ADC_ApplySampleGear(target_gear);
  }
}

void ADC_SetFilterSweepSampleGearForFrequency(uint32_t freq_hz)
{
  uint8_t target_gear = ADC_SelectFilterSweepGearForFrequency(freq_hz);
  if (target_gear != current_gear) {
    ADC_ApplySampleGear(target_gear);
  }
}

float ADC_GetStableFrequency(void)
{
  return freq_stable;
}

float ADC_GetFinalFrequency(void)
{
  return freq_final;
}

FreqSource_t ADC_GetCurrentFreqSource(void)
{
  return current_freq_source;
}

uint8_t ADC_IsGearLocked(void)
{
  return gear_state.gear_locked;
}

/* USER CODE END 0 */

ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;

/* ADC1 init function */
void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Configure the global features of the ADC (Clock, Resolution, Data Alignment and number of conversion)
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.ScanConvMode = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_RISING;
  hadc1.Init.ExternalTrigConv = ADC_EXTERNALTRIGCONV_T3_TRGO;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DMAContinuousRequests = ENABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_10;
  sConfig.Rank = 1;
  sConfig.SamplingTime = ADC_SAMPLETIME_3CYCLES;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

void HAL_ADC_MspInit(ADC_HandleTypeDef* adcHandle)
{

  GPIO_InitTypeDef GPIO_InitStruct = {0};
  if(adcHandle->Instance==ADC1)
  {
  /* USER CODE BEGIN ADC1_MspInit 0 */

  /* USER CODE END ADC1_MspInit 0 */
    /* ADC1 clock enable */
    __HAL_RCC_ADC1_CLK_ENABLE();

    __HAL_RCC_GPIOC_CLK_ENABLE();
    /**ADC1 GPIO Configuration
    PC0     ------> ADC1_IN10
    */
    GPIO_InitStruct.Pin = GPIO_PIN_0;
    GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

    /* ADC1 DMA Init */
    /* ADC1 Init */
    hdma_adc1.Instance = DMA2_Stream0;
    hdma_adc1.Init.Channel = DMA_CHANNEL_0;
    hdma_adc1.Init.Direction = DMA_PERIPH_TO_MEMORY;
    hdma_adc1.Init.PeriphInc = DMA_PINC_DISABLE;
    hdma_adc1.Init.MemInc = DMA_MINC_ENABLE;
    hdma_adc1.Init.PeriphDataAlignment = DMA_PDATAALIGN_HALFWORD;
    hdma_adc1.Init.MemDataAlignment = DMA_MDATAALIGN_HALFWORD;
    hdma_adc1.Init.Mode = DMA_CIRCULAR;
    hdma_adc1.Init.Priority = DMA_PRIORITY_HIGH;
    hdma_adc1.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
    if (HAL_DMA_Init(&hdma_adc1) != HAL_OK)
    {
      Error_Handler();
    }

    __HAL_LINKDMA(adcHandle,DMA_Handle,hdma_adc1);

  /* USER CODE BEGIN ADC1_MspInit 1 */

  /* USER CODE END ADC1_MspInit 1 */
  }
}

void HAL_ADC_MspDeInit(ADC_HandleTypeDef* adcHandle)
{

  if(adcHandle->Instance==ADC1)
  {
  /* USER CODE BEGIN ADC1_MspDeInit 0 */

  /* USER CODE END ADC1_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_ADC1_CLK_DISABLE();

    /**ADC1 GPIO Configuration
    PC0     ------> ADC1_IN10
    */
    HAL_GPIO_DeInit(GPIOC, GPIO_PIN_0);

    /* ADC1 DMA DeInit */
    HAL_DMA_DeInit(adcHandle->DMA_Handle);
  /* USER CODE BEGIN ADC1_MspDeInit 1 */

  /* USER CODE END ADC1_MspDeInit 1 */
  }
}

/* USER CODE BEGIN 1 */

/* USER CODE END 1 */
