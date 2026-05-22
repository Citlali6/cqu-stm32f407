/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    bode.c
  * @brief   Filter response sweep, serial export, and OLED result page.
  ******************************************************************************
  * @note    The old OLED curve drawing has been replaced by a measurement
  *          workflow: sweep DAC frequency, average ADC Vpp, export CSV rows,
  *          classify filter type, and show cutoff/bandwidth on OLED.
  ******************************************************************************
  */
/* USER CODE END Header */
#include "bode.h"

#include "adc.h"
#include "dac.h"
#include "ssd1306.h"
#include <math.h>
#include <stdio.h>

#define FILTER_SWEEP_MIN_HZ        10U
#define FILTER_SWEEP_MAX_HZ        5000U
#define FILTER_SWEEP_POINTS        120U
#define FILTER_SWEEP_PASSES        1U
#define FILTER_DWELL_MS            700U
#define FILTER_SETTLE_MS           220U
#define FILTER_FINE_START_HZ       50U
#define FILTER_FINE_END_HZ         250U
#define FILTER_FINE_STEP_HZ        5U
#define FILTER_LOW_POINTS          8U
#define FILTER_FINE_POINTS         41U
#define FILTER_EDGE_POINTS         6U
#define FILTER_MIN_VALID_VPP       0.005f
#define FILTER_CUTOFF_DB          -3.0f
#define FILTER_EDGE_ATTEN_DB      -6.0f
#define FILTER_GAIN_FLOOR_DB      -80.0f
#define FILTER_DAC_INPUT_VPP       2.90f
#define FILTER_FLAT_MAX_DROP_DB    2.0f
#define FILTER_REPEAT_OUTLIER_REL  0.35f
#define FILTER_PHASE_DEG_TO_RAD    0.01745329252f
#define FILTER_PHASE_RAD_TO_DEG    57.2957795131f
#define FILTER_PHASE_MAX_SAMPLES   48U
#define FILTER_PHASE_MIN_SAMPLES   4U
#define FILTER_PHASE_CLUSTER_DEG   30.0f  /* Reject isolated phase frames outside the main cluster. */
#define FILTER_PHASE_MIN_QUALITY   0.72f
#define FILTER_PHASE_MIN_CLUSTER   0.60f
#define FILTER_PHASE_MIN_RESULTANT 0.90f
#define BODE_OLED_LINE_CHARS       14U
#define BODE_OLED_LINE_LEN         (BODE_OLED_LINE_CHARS + 1U)

/* Sweep results are kept by point index so OLED, serial export, and analysis
 * use the same measured data. DATA serial columns are append-only for tool
 * compatibility.
 */
static uint32_t sweep_freq_table[FILTER_SWEEP_POINTS];
static float point_freq_actual[FILTER_SWEEP_POINTS];
static float point_vpp_sum[FILTER_SWEEP_POINTS];
static uint8_t point_pass_count[FILTER_SWEEP_POINTS];
static float latest_gain_db[FILTER_SWEEP_POINTS];

static FilterResult_t filter_result;
static uint32_t point_start_tick = 0U;
static float current_point_vpp_sum = 0.0f;
static float current_point_phase_values[FILTER_PHASE_MAX_SAMPLES];
static float current_point_phase_weights[FILTER_PHASE_MAX_SAMPLES];
static uint16_t current_point_sample_count = 0U;
static uint16_t current_point_phase_count = 0U;
static uint8_t summary_printed = 0U;

static uint32_t BODE_RoundToStep(float value, uint32_t step)
{
  uint32_t rounded = (uint32_t)((value + ((float)step * 0.5f)) / (float)step);
  rounded *= step;
  if (rounded < FILTER_SWEEP_MIN_HZ) rounded = FILTER_SWEEP_MIN_HZ;
  if (rounded > FILTER_SWEEP_MAX_HZ) rounded = FILTER_SWEEP_MAX_HZ;
  return rounded;
}

static void BODE_BuildSweepTable(void)
{
  for (uint16_t i = 0U; i < FILTER_SWEEP_POINTS; i++) {
    if (i < FILTER_LOW_POINTS) {
      sweep_freq_table[i] = FILTER_SWEEP_MIN_HZ + (i * 5U);
    } else if (i < (FILTER_LOW_POINTS + FILTER_FINE_POINTS)) {
      uint16_t fine_idx = i - FILTER_LOW_POINTS;
      sweep_freq_table[i] = FILTER_FINE_START_HZ + (fine_idx * FILTER_FINE_STEP_HZ);
    } else {
      uint16_t log_idx = i - FILTER_LOW_POINTS - FILTER_FINE_POINTS;
      uint16_t log_count = FILTER_SWEEP_POINTS - FILTER_LOW_POINTS - FILTER_FINE_POINTS;
      float ratio = (log_count > 1U) ? ((float)log_idx / (float)(log_count - 1U)) : 0.0f;
      float f0 = 260.0f;
      float f1 = (float)FILTER_SWEEP_MAX_HZ;
      float freq = f0 * powf(f1 / f0, ratio);
      sweep_freq_table[i] = BODE_RoundToStep(freq, 5U);
    }

    if ((i > 0U) && (sweep_freq_table[i] <= sweep_freq_table[i - 1U])) {
      sweep_freq_table[i] = sweep_freq_table[i - 1U] + 5U;
      if (sweep_freq_table[i] > FILTER_SWEEP_MAX_HZ) {
        sweep_freq_table[i] = FILTER_SWEEP_MAX_HZ;
      }
    }
  }
}

const char *BODE_FilterTypeName(FilterType_t type)
{
  switch (type) {
    case FILTER_TYPE_LOWPASS:
      return "LowPass";
    case FILTER_TYPE_HIGHPASS:
      return "HighPass";
    case FILTER_TYPE_BANDPASS:
      return "BandPass";
    case FILTER_TYPE_BANDSTOP:
      return "BandStop";
    default:
      return "Unknown";
  }
}

static float BODE_GetPointVpp(uint16_t idx)
{
  if ((idx >= FILTER_SWEEP_POINTS) || (point_pass_count[idx] == 0U)) {
    return 0.0f;
  }

  return point_vpp_sum[idx] / (float)point_pass_count[idx];
}

static float BODE_GetPointFreq(uint16_t idx)
{
  if (idx >= FILTER_SWEEP_POINTS) {
    return 0.0f;
  }

  if (point_freq_actual[idx] > 0.0f) {
    return point_freq_actual[idx];
  }

  return (float)sweep_freq_table[idx];
}

static uint8_t BODE_HasEdgeCoverage(void)
{
  if (FILTER_SWEEP_POINTS <= FILTER_EDGE_POINTS) {
    return 0U;
  }

  for (uint16_t i = 0U; i < FILTER_EDGE_POINTS; i++) {
    if (point_pass_count[i] == 0U) {
      return 0U;
    }
  }

  for (uint16_t i = FILTER_SWEEP_POINTS - FILTER_EDGE_POINTS; i < FILTER_SWEEP_POINTS; i++) {
    if (point_pass_count[i] == 0U) {
      return 0U;
    }
  }

  return 1U;
}

static float BODE_StorePointVpp(uint16_t idx, float measured_vpp)
{
  if ((idx >= FILTER_SWEEP_POINTS) || (measured_vpp < FILTER_MIN_VALID_VPP)) {
    return BODE_GetPointVpp(idx);
  }

  if (point_pass_count[idx] > 0U) {
    float previous_vpp = BODE_GetPointVpp(idx);
    float ref_vpp = (previous_vpp > measured_vpp) ? previous_vpp : measured_vpp;
    float rel_delta = (ref_vpp > FILTER_MIN_VALID_VPP) ?
                      (fabsf(measured_vpp - previous_vpp) / ref_vpp) : 0.0f;

    if (rel_delta > FILTER_REPEAT_OUTLIER_REL) {
      if (measured_vpp > previous_vpp) {
        point_vpp_sum[idx] = measured_vpp;
        point_pass_count[idx] = 1U;
      }
      return BODE_GetPointVpp(idx);
    }
  }

  point_vpp_sum[idx] += measured_vpp;
  if (point_pass_count[idx] < 255U) {
    point_pass_count[idx]++;
  }

  return BODE_GetPointVpp(idx);
}

static float BODE_GainDb(float vpp, float ref_vpp)
{
  if ((vpp < FILTER_MIN_VALID_VPP) || (ref_vpp < FILTER_MIN_VALID_VPP)) {
    return FILTER_GAIN_FLOOR_DB;
  }

  float db = 20.0f * log10f(vpp / ref_vpp);
  if (db < FILTER_GAIN_FLOOR_DB) {
    db = FILTER_GAIN_FLOOR_DB;
  }
  return db;
}

static float BODE_InterpolateCrossing(float f1, float db1, float f2, float db2, float target_db)
{
  if (fabsf(db2 - db1) < 1e-6f) {
    return f2;
  }

  float ratio = (target_db - db1) / (db2 - db1);
  if (ratio < 0.0f) ratio = 0.0f;
  if (ratio > 1.0f) ratio = 1.0f;

  float log_f1 = log10f(f1);
  float log_f2 = log10f(f2);
  return powf(10.0f, log_f1 + ratio * (log_f2 - log_f1));
}

static float BODE_WrapDegrees(float value)
{
  while (value > 180.0f) {
    value -= 360.0f;
  }
  while (value < -180.0f) {
    value += 360.0f;
  }
  return value;
}

/* Pick the dominant circular phase cluster for a sweep point.
 * This filters occasional frame-level phase outliers without smoothing across
 * different frequencies, so real phase transitions are preserved.
 */
static uint8_t BODE_GetRobustPointPhase(float *phase_deg)
{
  if ((phase_deg == NULL) || (current_point_phase_count < FILTER_PHASE_MIN_SAMPLES)) {
    return 0U;
  }

  uint16_t best_count = 0U;
  float best_sin_sum = 0.0f;
  float best_cos_sum = 0.0f;
  float best_weight_sum = 0.0f;
  float best_strength = 0.0f;
  float total_weight = 0.0f;

  for (uint16_t i = 0U; i < current_point_phase_count; i++) {
    total_weight += current_point_phase_weights[i];
  }

  for (uint16_t i = 0U; i < current_point_phase_count; i++) {
    float center = current_point_phase_values[i];
    uint16_t cluster_count = 0U;
    float sin_sum = 0.0f;
    float cos_sum = 0.0f;
    float weight_sum = 0.0f;

    for (uint16_t j = 0U; j < current_point_phase_count; j++) {
      float delta = fabsf(BODE_WrapDegrees(current_point_phase_values[j] - center));
      if (delta <= FILTER_PHASE_CLUSTER_DEG) {
        float phase_rad = current_point_phase_values[j] * FILTER_PHASE_DEG_TO_RAD;
        float weight = current_point_phase_weights[j];
        sin_sum += sinf(phase_rad) * weight;
        cos_sum += cosf(phase_rad) * weight;
        weight_sum += weight;
        cluster_count++;
      }
    }

    float strength = (sin_sum * sin_sum) + (cos_sum * cos_sum);
    if ((weight_sum > best_weight_sum) ||
        ((weight_sum == best_weight_sum) && (cluster_count > best_count)) ||
        ((weight_sum == best_weight_sum) && (cluster_count == best_count) && (strength > best_strength))) {
      best_count = cluster_count;
      best_sin_sum = sin_sum;
      best_cos_sum = cos_sum;
      best_weight_sum = weight_sum;
      best_strength = strength;
    }
  }

  if ((best_count < FILTER_PHASE_MIN_SAMPLES) ||
      (best_weight_sum <= 0.0f) ||
      (best_weight_sum < (total_weight * FILTER_PHASE_MIN_CLUSTER)) ||
      (best_count < ((current_point_phase_count + 1U) / 2U))) {
    return 0U;
  }

  float resultant = sqrtf(best_strength) / best_weight_sum;
  if (resultant < FILTER_PHASE_MIN_RESULTANT) {
    return 0U;
  }

  *phase_deg = BODE_WrapDegrees(atan2f(best_sin_sum, best_cos_sum) * FILTER_PHASE_RAD_TO_DEG);
  return 1U;
}

static uint8_t BODE_FindLowpassCutoff(float *gain_db, float *cutoff_hz)
{
  for (uint16_t i = 0U; i < (FILTER_SWEEP_POINTS - 1U); i++) {
    if ((gain_db[i] >= FILTER_CUTOFF_DB) && (gain_db[i + 1U] < FILTER_CUTOFF_DB)) {
      *cutoff_hz = BODE_InterpolateCrossing(BODE_GetPointFreq(i), gain_db[i],
                                            BODE_GetPointFreq(i + 1U), gain_db[i + 1U],
                                            FILTER_CUTOFF_DB);
      return 1U;
    }
  }

  return 0U;
}

static uint8_t BODE_FindHighpassCutoff(float *gain_db, float *cutoff_hz)
{
  for (uint16_t i = 0U; i < (FILTER_SWEEP_POINTS - 1U); i++) {
    if ((gain_db[i] < FILTER_CUTOFF_DB) && (gain_db[i + 1U] >= FILTER_CUTOFF_DB)) {
      *cutoff_hz = BODE_InterpolateCrossing(BODE_GetPointFreq(i), gain_db[i],
                                            BODE_GetPointFreq(i + 1U), gain_db[i + 1U],
                                            FILTER_CUTOFF_DB);
      return 1U;
    }
  }

  return 0U;
}

static uint8_t BODE_FindBandpassCutoffs(uint16_t peak_idx, float *gain_db,
                                        float *low_hz, float *high_hz)
{
  uint8_t found_low = 0U;
  uint8_t found_high = 0U;

  for (uint16_t i = peak_idx; i > 0U; i--) {
    if ((gain_db[i] >= FILTER_CUTOFF_DB) && (gain_db[i - 1U] < FILTER_CUTOFF_DB)) {
      *low_hz = BODE_InterpolateCrossing(BODE_GetPointFreq(i - 1U), gain_db[i - 1U],
                                         BODE_GetPointFreq(i), gain_db[i],
                                         FILTER_CUTOFF_DB);
      found_low = 1U;
      break;
    }
  }

  for (uint16_t i = peak_idx; i < (FILTER_SWEEP_POINTS - 1U); i++) {
    if ((gain_db[i] >= FILTER_CUTOFF_DB) && (gain_db[i + 1U] < FILTER_CUTOFF_DB)) {
      *high_hz = BODE_InterpolateCrossing(BODE_GetPointFreq(i), gain_db[i],
                                          BODE_GetPointFreq(i + 1U), gain_db[i + 1U],
                                          FILTER_CUTOFF_DB);
      found_high = 1U;
      break;
    }
  }

  return (uint8_t)(found_low && found_high);
}

static uint8_t BODE_FindBandstopCutoffs(uint16_t notch_idx, float *gain_db,
                                        float *low_hz, float *high_hz)
{
  uint8_t found_low = 0U;
  uint8_t found_high = 0U;

  for (uint16_t i = notch_idx; i > 0U; i--) {
    if ((gain_db[i] < FILTER_CUTOFF_DB) && (gain_db[i - 1U] >= FILTER_CUTOFF_DB)) {
      *low_hz = BODE_InterpolateCrossing(BODE_GetPointFreq(i - 1U), gain_db[i - 1U],
                                         BODE_GetPointFreq(i), gain_db[i],
                                         FILTER_CUTOFF_DB);
      found_low = 1U;
      break;
    }
  }

  for (uint16_t i = notch_idx; i < (FILTER_SWEEP_POINTS - 1U); i++) {
    if ((gain_db[i] < FILTER_CUTOFF_DB) && (gain_db[i + 1U] >= FILTER_CUTOFF_DB)) {
      *high_hz = BODE_InterpolateCrossing(BODE_GetPointFreq(i), gain_db[i],
                                          BODE_GetPointFreq(i + 1U), gain_db[i + 1U],
                                          FILTER_CUTOFF_DB);
      found_high = 1U;
      break;
    }
  }

  return (uint8_t)(found_low && found_high);
}

static float BODE_MeanGain(float *gain_db, uint16_t start, uint16_t count)
{
  float sum = 0.0f;
  uint16_t used = 0U;
  uint16_t end = start + count;
  if (end > FILTER_SWEEP_POINTS) {
    end = FILTER_SWEEP_POINTS;
  }

  for (uint16_t i = start; i < end; i++) {
    if (point_pass_count[i] > 0U) {
      sum += gain_db[i];
      used++;
    }
  }

  return (used > 0U) ? (sum / (float)used) : FILTER_GAIN_FLOOR_DB;
}

static void BODE_UpdateAnalysis(void)
{
  float max_vpp = 0.0f;
  float min_vpp = 1.0e9f;
  uint16_t max_idx = 0U;
  uint16_t min_idx = 0U;
  uint16_t valid_count = 0U;

  for (uint16_t i = 0U; i < FILTER_SWEEP_POINTS; i++) {
    float vpp = BODE_GetPointVpp(i);
    if (vpp >= FILTER_MIN_VALID_VPP) {
      valid_count++;
      if (vpp > max_vpp) {
        max_vpp = vpp;
        max_idx = i;
      }
      if (vpp < min_vpp) {
        min_vpp = vpp;
        min_idx = i;
      }
    }
  }

  filter_result.valid = 0U;
  if ((valid_count < 8U) || (max_vpp < FILTER_MIN_VALID_VPP)) {
    return;
  }

  for (uint16_t i = 0U; i < FILTER_SWEEP_POINTS; i++) {
    latest_gain_db[i] = BODE_GainDb(BODE_GetPointVpp(i), max_vpp);
  }

  float low_edge_db = BODE_MeanGain(latest_gain_db, 0U, FILTER_EDGE_POINTS);
  float high_edge_db = BODE_MeanGain(latest_gain_db,
                                     FILTER_SWEEP_POINTS - FILTER_EDGE_POINTS,
                                     FILTER_EDGE_POINTS);
  float max_drop_db = -latest_gain_db[min_idx];

  FilterType_t type = FILTER_TYPE_UNKNOWN;
  uint8_t peak_is_middle = ((max_idx > FILTER_EDGE_POINTS) &&
                            (max_idx < (FILTER_SWEEP_POINTS - FILTER_EDGE_POINTS)));
  uint8_t notch_is_middle = ((min_idx > FILTER_EDGE_POINTS) &&
                             (min_idx < (FILTER_SWEEP_POINTS - FILTER_EDGE_POINTS)));

  if ((low_edge_db <= FILTER_EDGE_ATTEN_DB) &&
      (high_edge_db <= FILTER_EDGE_ATTEN_DB) &&
      peak_is_middle) {
    type = FILTER_TYPE_BANDPASS;
  } else if ((low_edge_db >= FILTER_EDGE_ATTEN_DB) &&
             (high_edge_db >= FILTER_EDGE_ATTEN_DB) &&
             notch_is_middle &&
             (latest_gain_db[min_idx] <= FILTER_EDGE_ATTEN_DB)) {
    type = FILTER_TYPE_BANDSTOP;
  } else if (low_edge_db >= high_edge_db) {
    type = FILTER_TYPE_LOWPASS;
  } else {
    type = FILTER_TYPE_HIGHPASS;
  }

  float low_hz = 0.0f;
  float high_hz = 0.0f;
  float center_hz = 0.0f;
  float bandwidth_hz = 0.0f;

  if (max_drop_db <= FILTER_FLAT_MAX_DROP_DB) {
    type = FILTER_TYPE_UNKNOWN;
  } else if (type == FILTER_TYPE_BANDPASS) {
    if (!BODE_FindBandpassCutoffs(max_idx, latest_gain_db, &low_hz, &high_hz)) {
      low_hz = (float)FILTER_SWEEP_MIN_HZ;
      high_hz = (float)FILTER_SWEEP_MAX_HZ;
    }
    bandwidth_hz = (high_hz > low_hz) ? (high_hz - low_hz) : 0.0f;
    center_hz = (low_hz > 0.0f) ? sqrtf(low_hz * high_hz) : (float)sweep_freq_table[max_idx];
  } else if (type == FILTER_TYPE_BANDSTOP) {
    if (!BODE_FindBandstopCutoffs(min_idx, latest_gain_db, &low_hz, &high_hz)) {
      low_hz = (float)FILTER_SWEEP_MIN_HZ;
      high_hz = (float)FILTER_SWEEP_MAX_HZ;
    }
    bandwidth_hz = (high_hz > low_hz) ? (high_hz - low_hz) : 0.0f;
    center_hz = (low_hz > 0.0f) ? sqrtf(low_hz * high_hz) : (float)sweep_freq_table[min_idx];
  } else if (type == FILTER_TYPE_LOWPASS) {
    if (!BODE_FindLowpassCutoff(latest_gain_db, &high_hz)) {
      high_hz = (float)FILTER_SWEEP_MAX_HZ;
    }
    low_hz = 0.0f;
    bandwidth_hz = high_hz;
    center_hz = high_hz;
  } else {
    if (!BODE_FindHighpassCutoff(latest_gain_db, &low_hz)) {
      low_hz = (float)FILTER_SWEEP_MIN_HZ;
    }
    high_hz = (float)FILTER_SWEEP_MAX_HZ;
    bandwidth_hz = (high_hz > low_hz) ? (high_hz - low_hz) : 0.0f;
    center_hz = low_hz;
  }

  filter_result.type = type;
  filter_result.cutoff_low_hz = low_hz;
  filter_result.cutoff_high_hz = high_hz;
  filter_result.bandwidth_hz = bandwidth_hz;
  filter_result.center_hz = center_hz;
  filter_result.peak_freq_hz = BODE_GetPointFreq(max_idx);
  filter_result.peak_vpp = max_vpp;
  filter_result.min_gain_db = latest_gain_db[min_idx];
  filter_result.valid = 1U;
}

static void BODE_PrintSummary(void)
{
  if ((!filter_result.valid) || summary_printed) {
    return;
  }

  printf("SUMMARY,%s,%.2f,%.2f,%.2f,%.2f,%.2f,%.6f,%.2f,%.2f\r\n",
         BODE_FilterTypeName(filter_result.type),
         filter_result.cutoff_low_hz,
         filter_result.cutoff_high_hz,
         filter_result.bandwidth_hz,
         filter_result.center_hz,
         filter_result.peak_freq_hz,
         filter_result.peak_vpp,
         BODE_GainDb(filter_result.peak_vpp, FILTER_DAC_INPUT_VPP),
         filter_result.min_gain_db);
  summary_printed = 1U;
}

static void BODE_ResetPointAccumulator(void)
{
  current_point_vpp_sum = 0.0f;
  current_point_sample_count = 0U;
  current_point_phase_count = 0U;
  point_start_tick = HAL_GetTick();
}

static void BODE_StartCurrentPoint(void)
{
  uint32_t freq_hz = sweep_freq_table[filter_result.point_index];
  DAC_UpdateFrequency_Adaptive(freq_hz);
  float actual_freq_hz = DAC_GetActualFrequencyHz();
  if (actual_freq_hz <= 0.0f) {
    actual_freq_hz = (float)freq_hz;
  }
  point_freq_actual[filter_result.point_index] = actual_freq_hz;
  ADC_SetFilterSweepSampleGearForFrequency((uint32_t)(point_freq_actual[filter_result.point_index] + 0.5f));
  ADC_RestartForFilterSweepPoint();
  BODE_ResetPointAccumulator();
}

static void BODE_FinalizeCurrentPoint(void)
{
  uint16_t idx = filter_result.point_index;
  float avg_vpp = 0.0f;

  if (current_point_sample_count > 0U) {
    avg_vpp = current_point_vpp_sum / (float)current_point_sample_count;
  }
  float phase_deg = 0.0f;
  uint8_t phase_valid = BODE_GetRobustPointPhase(&phase_deg);

  float stored_vpp = BODE_StorePointVpp(idx, avg_vpp);

  BODE_UpdateAnalysis();

  float ref_vpp = (filter_result.peak_vpp >= FILTER_MIN_VALID_VPP) ?
                  filter_result.peak_vpp : avg_vpp;
  float gain_db = BODE_GainDb(stored_vpp, ref_vpp);

  if (phase_valid != 0U) {
    printf("DATA,%u,%u,%.3f,%.6f,%.2f,%.2f,%lu,%.2f\r\n",
           filter_result.pass,
           idx,
           BODE_GetPointFreq(idx),
           stored_vpp,
           gain_db,
           BODE_GainDb(stored_vpp, FILTER_DAC_INPUT_VPP),
           sweep_freq_table[idx],
           phase_deg);
  } else {
    printf("DATA,%u,%u,%.3f,%.6f,%.2f,%.2f,%lu,\r\n",
           filter_result.pass,
           idx,
           BODE_GetPointFreq(idx),
           stored_vpp,
           gain_db,
           BODE_GainDb(stored_vpp, FILTER_DAC_INPUT_VPP),
           sweep_freq_table[idx]);
  }
}

void BODE_Init(void)
{
  BODE_BuildSweepTable();

  for (uint16_t i = 0U; i < FILTER_SWEEP_POINTS; i++) {
    point_freq_actual[i] = (float)sweep_freq_table[i];
    point_vpp_sum[i] = 0.0f;
    point_pass_count[i] = 0U;
    latest_gain_db[i] = FILTER_GAIN_FLOOR_DB;
  }

  filter_result.type = FILTER_TYPE_UNKNOWN;
  filter_result.cutoff_low_hz = 0.0f;
  filter_result.cutoff_high_hz = 0.0f;
  filter_result.bandwidth_hz = 0.0f;
  filter_result.center_hz = 0.0f;
  filter_result.peak_freq_hz = 0.0f;
  filter_result.peak_vpp = 0.0f;
  filter_result.min_gain_db = 0.0f;
  filter_result.valid = 0U;
  filter_result.complete = 0U;
  filter_result.pass = 1U;
  filter_result.point_index = 0U;
  filter_result.point_count = FILTER_SWEEP_POINTS;
  summary_printed = 0U;

  printf("#FILTER_SWEEP_BEGIN\r\n");
  printf("#DATA,pass,index,freq_actual_hz,vpp_v,gain_db_peak_norm,gain_db_dac_ref,freq_set_hz,phase_deg\r\n");
  printf("#SUMMARY,type,fc_low_hz,fc_high_hz,bandwidth_hz,center_hz,peak_freq_actual_hz,peak_vpp,peak_gain_db_dac_ref,min_gain_db\r\n");

  BODE_StartCurrentPoint();
}

void BODE_Service(uint32_t now_tick, uint8_t sample_ready, float vpp)
{
  if (filter_result.complete) {
    return;
  }

  if (sample_ready && ((now_tick - point_start_tick) >= FILTER_SETTLE_MS)) {
    if (vpp >= 0.0f) {
      current_point_vpp_sum += vpp;
      current_point_sample_count++;
    }
    if ((global_phase_valid != 0U) &&
        (global_phase_quality >= FILTER_PHASE_MIN_QUALITY) &&
        (current_point_phase_count < FILTER_PHASE_MAX_SAMPLES)) {
      current_point_phase_values[current_point_phase_count] = global_phase_deg;
      current_point_phase_weights[current_point_phase_count] = global_phase_quality;
      current_point_phase_count++;
    }
  }

  if ((now_tick - point_start_tick) < FILTER_DWELL_MS) {
    return;
  }

  BODE_FinalizeCurrentPoint();

  if ((filter_result.point_index + 1U) < FILTER_SWEEP_POINTS) {
    filter_result.point_index++;
  } else if (filter_result.pass < FILTER_SWEEP_PASSES) {
    filter_result.pass++;
    filter_result.point_index = 0U;
  } else {
    filter_result.complete = 1U;
    BODE_PrintSummary();
    printf("#FILTER_SWEEP_DONE\r\n");
    return;
  }

  BODE_StartCurrentPoint();
}

const FilterResult_t *BODE_GetResult(void)
{
  return &filter_result;
}

static void BODE_FormatFreqLine(char *line, uint32_t len, const char *label, float freq_hz)
{
  uint32_t value_hz = (uint32_t)(freq_hz + 0.5f);
  snprintf(line, len, "%s:%luHz", label, value_hz);
}

static void BODE_FormatProgressLine(char *line, uint32_t len)
{
  uint16_t count = (filter_result.point_count > 0U) ? filter_result.point_count : 1U;
  uint16_t idx = filter_result.point_index;
  uint16_t pct = (uint16_t)((idx * 100U) / count);
  uint32_t freq_hz = (uint32_t)(BODE_GetPointFreq(idx) + 0.5f);

  snprintf(line, len, "P%u %u%% F:%lu",
           filter_result.pass,
           pct,
           freq_hz);
}

void BODE_DrawPage(void)
{
  char line1[BODE_OLED_LINE_LEN];
  char line2[BODE_OLED_LINE_LEN];
  char line3[BODE_OLED_LINE_LEN];
  char line4[BODE_OLED_LINE_LEN];
  uint8_t show_result = (uint8_t)(filter_result.valid &&
                                  (filter_result.complete || BODE_HasEdgeCoverage()));

  OLED_Clear();

  if (!show_result) {
    snprintf(line1, sizeof(line1), "Measuring");
    snprintf(line2, sizeof(line2), "Pass:%u/%u",
             filter_result.pass, (uint8_t)FILTER_SWEEP_PASSES);
    BODE_FormatFreqLine(line3, sizeof(line3), "F", BODE_GetPointFreq(filter_result.point_index));
    BODE_FormatProgressLine(line4, sizeof(line4));
  } else {
    snprintf(line1, sizeof(line1), "Type:%s", BODE_FilterTypeName(filter_result.type));

    if (filter_result.type == FILTER_TYPE_UNKNOWN) {
      BODE_FormatFreqLine(line2, sizeof(line2), "Pk", filter_result.peak_freq_hz);
      snprintf(line3, sizeof(line3), "Drop:%.1fdB", -filter_result.min_gain_db);
      if (!filter_result.complete) {
        BODE_FormatProgressLine(line4, sizeof(line4));
      } else {
        snprintf(line4, sizeof(line4), "No cutoff");
      }
    } else if (filter_result.type == FILTER_TYPE_LOWPASS) {
      BODE_FormatFreqLine(line2, sizeof(line2), "Fc", filter_result.cutoff_high_hz);
      BODE_FormatFreqLine(line3, sizeof(line3), "Pk", filter_result.peak_freq_hz);
      if (!filter_result.complete) {
        BODE_FormatProgressLine(line4, sizeof(line4));
      } else {
        snprintf(line4, sizeof(line4), "Done");
      }
    } else if (filter_result.type == FILTER_TYPE_HIGHPASS) {
      BODE_FormatFreqLine(line2, sizeof(line2), "Fc", filter_result.cutoff_low_hz);
      BODE_FormatFreqLine(line3, sizeof(line3), "BW", filter_result.bandwidth_hz);
      if (!filter_result.complete) {
        BODE_FormatProgressLine(line4, sizeof(line4));
      } else {
        snprintf(line4, sizeof(line4), "Done");
      }
    } else {
      BODE_FormatFreqLine(line2, sizeof(line2), "F1", filter_result.cutoff_low_hz);
      BODE_FormatFreqLine(line3, sizeof(line3), "F2", filter_result.cutoff_high_hz);
      if (!filter_result.complete) {
        BODE_FormatProgressLine(line4, sizeof(line4));
      } else {
        BODE_FormatFreqLine(line4, sizeof(line4), "BW", filter_result.bandwidth_hz);
      }
    }
  }

  OLED_ShowString(0, 0, line1);
  OLED_ShowString(0, 16, line2);
  OLED_ShowString(0, 32, line3);
  OLED_ShowString(0, 48, line4);
  OLED_Refresh();
}
