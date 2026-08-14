#include "tjc_display.h"

#include "ad9226.h"
#include <math.h>

typedef struct
{
  float b0;
  float b1;
  float b2;
  float a1;
  float a2;
} TJC_BiquadCoeff;

/* 串口屏显示参数：
 * s0通道0显示上半屏时域波形，s0通道1显示白线下方频谱图。
 * TJC_WAVE_POINTS 是一次发送给波形控件的显示点数，不是ADC原始采样点数。
 */
#define TJC_WAVE_POINTS 500U
#define TJC_REFRESH_MS 1500U
#define TJC_WAVEFORM_CHANNEL 0U
#define TJC_SPECTRUM_CHANNEL 1U
#define TJC_WAVE_BOTTOM_VALUE 150U
#define TJC_WAVE_TOP_VALUE 250U
#define TJC_WAVE_BOUNDARY_VALUE TJC_WAVE_BOTTOM_VALUE
#define TJC_WAVE_1T_X_SCALE_PERCENT 50U
#define TJC_WAVE_3T_X_SCALE_PERCENT 80U
#define TJC_WAVE_MEDIAN_ENABLE 1U
#define TJC_WAVE_MEDIAN_RADIUS 1U
#define TJC_WAVE_MEDIAN_SPIKE_ONLY 1U
#define TJC_WAVE_MEDIAN_SPIKE_THRESHOLD 20U
#define TJC_WAVE_MEDIAN_SPIKE_NEIGHBOR_DIFF 12U
#define TJC_WAVE_PHASE_AVG_ENABLE 0U
#define TJC_WAVE_PHASE_AVG_MAX_CYCLES 12U
#define TJC_WAVE_FIR_ENABLE 0U
#define TJC_WAVE_BIQUAD_ENABLE 1U
#define TJC_WAVE_BIQUAD_LOWCUT_X100 2U
#define TJC_WAVE_BIQUAD_HIGHCUT_X100 2000U
#define TJC_WAVE_BIQUAD_Q 0.7071f
#define TJC_WAVE_BIQUAD_PASSES 1U
#define TJC_WAVE_USE_ADDT 0U
#define TJC_WAVE_ADDT_READY_DELAY_MS 8U
#define TJC_WAVE_TX_PACE_POINTS 4U
#define TJC_WAVE_TX_PACE_MS 3U
#define TJC_WAVE_DEGLITCH_ENABLE 1U
#define TJC_WAVE_DEGLITCH_THRESHOLD 10U
#define TJC_WAVE_DEGLITCH_NEIGHBOR_DIFF 8U
#define TJC_WAVE_DEGLITCH_MAX_RUN 3U
#define TJC_WAVE_DEGLITCH_PASSES 1U
#define TJC_WAVE_SOFTEN_ENABLE 1U
/* 波形只在发送给串口屏前做1-2-1轻度平滑，不参与任何测量计算。 */
#define TJC_WAVE_SOFTEN_THRESHOLD 1U
#define TJC_WAVE_SOFTEN_MAX_STEP 2U
#define TJC_WAVE_SLOPE_LIMIT_ENABLE 1U
#define TJC_WAVE_MAX_PIXEL_STEP 8U
#define TJC_SPECTRUM_BOTTOM_VALUE 8U
#define TJC_SPECTRUM_TOP_VALUE 135U
#define TJC_SPECTRUM_TOP_HEADROOM 6U
#define TJC_SPECTRUM_MIN_HEIGHT 14U
#define TJC_SPECTRUM_STEM_HALF_WIDTH 0U
#define TJC_SPECTRUM_UA_MAX_FREQ_HZ 250000U
#define TJC_SPECTRUM_UB_MAX_FREQ_HZ 600000U
#define TJC_PI 3.14159265358979323846f
/* 当前显示对象：Ua、Ub、第三问Ub+uJ。不同对象对应不同文本控件。 */
#define TJC_SIGNAL_UA 0U
#define TJC_SIGNAL_UB 1U
#define TJC_SIGNAL_UB_ANTI_J 2U
/* 串口屏按钮发送的单字节命令。 */
#define TJC_CMD_UA_WAVE_1_CYCLE 0x01U
#define TJC_CMD_UA_WAVE_3_CYCLES 0x02U
#define TJC_CMD_UB_WAVE_1_CYCLE 0x03U
#define TJC_CMD_UB_WAVE_3_CYCLES 0x04U
#define TJC_CMD_UB_ANTI_J_WAVE_1_CYCLE 0x05U
#define TJC_CMD_UB_ANTI_J_WAVE_3_CYCLES 0x06U

static UART_HandleTypeDef *tjc_uart;
static volatile uint32_t tjc_send_count;
static volatile uint32_t tjc_uart_error_count;
static volatile uint32_t tjc_last_status;
static volatile uint32_t tjc_signal_mode = TJC_SIGNAL_UA;
static volatile uint32_t tjc_wave_cycles = 1U;
static volatile uint32_t tjc_rx_count;
static volatile uint32_t tjc_last_refresh_tick;
static volatile uint32_t tjc_force_refresh = 1U;
static volatile uint32_t tjc_wave_redraw_pending;
static volatile uint32_t tjc_source_start_index;
static volatile uint32_t tjc_source_samples;
static volatile uint32_t tjc_wave_glitch_fix_count;
static uint8_t tjc_rx_byte;
static uint8_t tjc_wave_values[TJC_WAVE_POINTS];
static uint8_t tjc_spectrum_values[TJC_WAVE_POINTS];
#if (TJC_WAVE_SOFTEN_ENABLE != 0U)
static uint8_t tjc_wave_soften_values[TJC_WAVE_POINTS];
#endif
#if (TJC_WAVE_BIQUAD_ENABLE != 0U)
static float tjc_wave_filter_work[TJC_WAVE_POINTS];
#endif

static void TJC_HandleRxByte(uint8_t data);
static uint32_t TJC_GetDisplayFilteredSample(uint32_t, uint32_t, uint32_t);
static uint32_t TJC_FindPeakStart(uint32_t, uint32_t, uint32_t, uint32_t *);
static uint32_t TJC_GetDisplaySample(uint32_t, uint32_t, uint32_t);
static uint32_t TJC_GetDisplayPhaseSample(uint32_t, uint32_t, uint32_t);
static uint32_t TJC_GetMedianSample(uint32_t);
static uint32_t TJC_MapWaveSample(uint32_t, uint32_t, uint32_t);
#if (TJC_WAVE_BIQUAD_ENABLE != 0U)
static void TJC_DesignLowPass(float, float, TJC_BiquadCoeff *);
static void TJC_DesignHighPass(float, float, TJC_BiquadCoeff *);
static void TJC_ApplyBiquad(float *, uint32_t, const TJC_BiquadCoeff *, uint32_t);
#endif
static void TJC_ApplyBiquadBandpass(uint8_t *, uint32_t, uint32_t);
static uint32_t TJC_AbsDiffU32(uint32_t, uint32_t);
static void TJC_RemoveWaveGlitches(uint8_t *, uint32_t);
static void TJC_LimitWaveSlope(uint8_t *, uint32_t, uint32_t);
static void TJC_SoftenWavePixels(uint8_t *, uint32_t, uint32_t);
static void TJC_AddSpectrumStem(uint32_t, uint32_t, uint32_t, uint32_t);
static void TJC_SendSpectrum(void);
static uint32_t TJC_SendWaveform(void);
static void TJC_SendMeasurements(void);
static void TJC_SendFrequencyLabel(const char *, uint32_t, uint32_t);
static void TJC_SendWaveClear(uint32_t);
#if (TJC_WAVE_USE_ADDT == 0U)
static void TJC_SendWavePoint(uint32_t, uint32_t);
#endif
static void TJC_SendWaveData(uint8_t *, uint32_t, uint32_t);
static void TJC_SendTextValue(const char *, uint32_t, const char *);
static void TJC_SendCommand(const char *);
static void TJC_SendCommandBuffer(char *, uint32_t);
static uint32_t TJC_AppendString(char *, uint32_t, const char *);
static uint32_t TJC_AppendU32(char *, uint32_t, uint32_t);
static void TJC_RequestWaveRedraw(uint32_t, uint32_t, AD9226_FilterMode);

/* 初始化串口屏：开启串口接收中断，复位后默认进入page0。 */
void TJC_Init(UART_HandleTypeDef *huart)
{
  tjc_uart = huart;
  tjc_signal_mode = TJC_SIGNAL_UA;
  tjc_wave_cycles = 1U;
  tjc_force_refresh = 1U;
  tjc_wave_redraw_pending = 0U;
  (void)HAL_UART_Receive_IT(tjc_uart, &tjc_rx_byte, 1U);
  HAL_Delay(500U);
  TJC_SendCommand("bkcmd=0");
  TJC_SendCommand("page 0");
  HAL_Delay(80U);
}

/* 每采完一帧ADC数据后刷新显示。
 * 数值按固定周期刷新；波形只在按下1T/3T按键后重画一次，画完保持。
 */
void TJC_Update(void)
{
  uint32_t now = HAL_GetTick();

  if ((tjc_force_refresh == 0U) &&
      (tjc_last_refresh_tick != 0U) &&
      ((now - tjc_last_refresh_tick) < TJC_REFRESH_MS))
  {
    return;
  }

  tjc_force_refresh = 0U;
  tjc_last_refresh_tick = now;
  TJC_SendMeasurements();

  if (tjc_wave_redraw_pending != 0U)
  {
    if (TJC_SendWaveform() != 0U)
    {
      tjc_wave_redraw_pending = 0U;
    }
  }
}

/* 处理串口屏按键命令：
 * 0x01/0x02 -> Ua 1T/3T，LIGHT滤波；
 * 0x03/0x04 -> Ub 1T/3T，LIGHT滤波；
 * 0x05/0x06 -> Ub+uJ 1T/3T，ANTI_J抗干扰滤波。
 */
static void TJC_HandleRxByte(uint8_t data)
{
  tjc_rx_count++;

  if ((data == TJC_CMD_UA_WAVE_1_CYCLE) || (data == '1'))
  {
    /* Ua显示1个完整周期。 */
    TJC_RequestWaveRedraw(TJC_SIGNAL_UA, 1U, AD9226_FILTER_LIGHT);
    return;
  }
  else if ((data == TJC_CMD_UA_WAVE_3_CYCLES) || (data == '3'))
  {
    /* Ua显示3个完整周期。 */
    TJC_RequestWaveRedraw(TJC_SIGNAL_UA, 3U, AD9226_FILTER_LIGHT);
    return;
  }
  else if (data == TJC_CMD_UB_WAVE_1_CYCLE)
  {
    /* Ub显示1个完整周期，串口屏按钮事件写：printh 03。 */
    TJC_RequestWaveRedraw(TJC_SIGNAL_UB, 1U, AD9226_FILTER_LIGHT);
    return;
  }
  else if (data == TJC_CMD_UB_WAVE_3_CYCLES)
  {
    /* Ub显示3个完整周期，串口屏按钮事件写：printh 04。 */
    TJC_RequestWaveRedraw(TJC_SIGNAL_UB, 3U, AD9226_FILTER_LIGHT);
    return;
  }
  else if (data == TJC_CMD_UB_ANTI_J_WAVE_1_CYCLE)
  {
    /* 第三问Ub+uJ显示1个完整周期，串口屏按钮事件写：printh 05。 */
    TJC_RequestWaveRedraw(TJC_SIGNAL_UB_ANTI_J, 1U, AD9226_FILTER_ANTI_J);
    return;
  }
  else if (data == TJC_CMD_UB_ANTI_J_WAVE_3_CYCLES)
  {
    /* 第三问Ub+uJ显示3个完整周期，串口屏按钮事件写：printh 06。 */
    TJC_RequestWaveRedraw(TJC_SIGNAL_UB_ANTI_J, 3U, AD9226_FILTER_ANTI_J);
    return;
  }
}

/* 保存本次显示模式，并通知AD9226下一帧使用对应滤波模式。 */
static void TJC_RequestWaveRedraw(uint32_t signal_mode,
                                  uint32_t cycles,
                                  AD9226_FilterMode filter_mode)
{
  tjc_signal_mode = signal_mode;
  tjc_wave_cycles = cycles;
  AD9226_SetSignalMode((signal_mode == TJC_SIGNAL_UA) ?
                       AD9226_SIGNAL_UA :
                       AD9226_SIGNAL_UB);
  AD9226_SetFilterMode(filter_mode);
  tjc_force_refresh = 1U;
  tjc_wave_redraw_pending = 1U;
}

static uint32_t TJC_FindPeakStart(uint32_t edge_index,
                                  uint32_t period_samples,
                                  uint32_t display_samples,
                                  uint32_t *peak_index)
{
  uint32_t total_samples = AD9226_TOTAL_SAMPLES;
  uint32_t latest_start;
  uint32_t search_end;
  uint32_t best_index;
  uint32_t best_sample = 0U;

  if ((peak_index == NULL) ||
      (period_samples < 2U) ||
      (display_samples == 0U) ||
      ((display_samples + 1U) >= total_samples))
  {
    return 0U;
  }

  latest_start = total_samples - display_samples - 1U;

  if (edge_index > latest_start)
  {
    edge_index = 0U;
  }

  search_end = edge_index + period_samples;

  if (search_end > latest_start)
  {
    search_end = latest_start;
  }

  if (search_end <= edge_index)
  {
    return 0U;
  }

  best_index = edge_index;

  /* 选择最近的峰值作为显示起点，让1T/3T的结束点保持同相位。 */
  for (uint32_t i = edge_index; i <= search_end; i++)
  {
    uint32_t sample = TJC_GetMedianSample(i);

    if (sample > best_sample)
    {
      best_sample = sample;
      best_index = i;
    }
  }

  if ((best_index + display_samples) >= total_samples)
  {
    return 0U;
  }

  *peak_index = best_index;
  return 1U;
}

static uint32_t TJC_GetDisplayFilteredSample(uint32_t start_index,
                                             uint32_t period_samples,
                                             uint32_t offset_q16)
{
  uint32_t index = offset_q16 >> 16;
  uint32_t frac = offset_q16 & 0xFFFFU;
  uint32_t current_sample;
  uint32_t next_sample;
  int32_t delta;

  if (period_samples == 0U)
  {
    return 0U;
  }

  current_sample = TJC_GetDisplaySample(start_index, period_samples, index);
  next_sample = TJC_GetDisplaySample(start_index, period_samples, index + 1U);
  delta = (int32_t)next_sample - (int32_t)current_sample;

  return (uint32_t)((int32_t)current_sample +
                    (int32_t)(((int64_t)delta * (int64_t)frac) >> 16));
}

static uint32_t TJC_GetDisplaySample(uint32_t start_index,
                                     uint32_t period_samples,
                                     uint32_t offset)
{
  if (period_samples == 0U)
  {
    return 0U;
  }

#if (TJC_WAVE_FIR_ENABLE != 0U)
  {
    uint32_t prev_offset = (offset == 0U) ? 0U : (offset - 1U);
    uint32_t prev = TJC_GetDisplayPhaseSample(start_index,
                                              period_samples,
                                              prev_offset);
    uint32_t curr = TJC_GetDisplayPhaseSample(start_index,
                                              period_samples,
                                              offset);
    uint32_t next = TJC_GetDisplayPhaseSample(start_index,
                                              period_samples,
                                              offset + 1U);

    return (prev + (curr * 2U) + next + 2U) / 4U;
  }
#else
  return TJC_GetDisplayPhaseSample(start_index, period_samples, offset);
#endif
}

static uint32_t TJC_GetDisplayPhaseSample(uint32_t start_index,
                                          uint32_t period_samples,
                                          uint32_t offset)
{
  uint32_t total_samples = AD9226_TOTAL_SAMPLES;
  uint32_t center_index;
#if (TJC_WAVE_PHASE_AVG_ENABLE != 0U)
  uint32_t sum = 0U;
  uint32_t count = 0U;
#endif

  if ((period_samples == 0U) || (start_index >= total_samples))
  {
    return 0U;
  }

  if (offset > ((total_samples - 1U) - start_index))
  {
    return TJC_GetMedianSample(total_samples - 1U);
  }

  center_index = start_index + offset;

#if (TJC_WAVE_PHASE_AVG_ENABLE != 0U)
  /* 可选的同相位多周期平均：保持显示偏移连续，减少3T内部断层。 */
  for (uint32_t cycle = 0U; cycle < TJC_WAVE_PHASE_AVG_MAX_CYCLES; cycle++)
  {
    uint32_t sample_index = center_index + (cycle * period_samples);

    if (sample_index >= total_samples)
    {
      break;
    }

    sum += TJC_GetMedianSample(sample_index);
    count++;
  }

  for (uint32_t cycle = 1U; cycle < TJC_WAVE_PHASE_AVG_MAX_CYCLES; cycle++)
  {
    uint32_t cycle_distance = cycle * period_samples;

    if (center_index < cycle_distance)
    {
      break;
    }

    sum += TJC_GetMedianSample(center_index - cycle_distance);
    count++;
  }

  if (count != 0U)
  {
    return (sum + (count / 2U)) / count;
  }
#endif

  return TJC_GetMedianSample(center_index);
}

static uint32_t TJC_GetMedianSample(uint32_t sample_index)
{
#if (TJC_WAVE_MEDIAN_ENABLE != 0U)
  uint32_t total_samples = AD9226_TOTAL_SAMPLES;
  uint32_t values[(TJC_WAVE_MEDIAN_RADIUS * 2U) + 1U];
  uint32_t center_index;
  uint32_t center_value;
  uint32_t median_value;
  uint32_t count = 0U;

  center_index = sample_index;
  if (center_index >= total_samples)
  {
    center_index = total_samples - 1U;
  }
  center_value = AD9226_GetSample(center_index);

  for (int32_t offset = -(int32_t)TJC_WAVE_MEDIAN_RADIUS;
       offset <= (int32_t)TJC_WAVE_MEDIAN_RADIUS;
       offset++)
  {
    int32_t index = (int32_t)center_index + offset;

    if (index < 0)
    {
      index = 0;
    }
    else if ((uint32_t)index >= total_samples)
    {
      index = (int32_t)(total_samples - 1U);
    }

    values[count++] = AD9226_GetSample((uint32_t)index);
  }

  for (uint32_t i = 1U; i < count; i++)
  {
    uint32_t key = values[i];
    uint32_t j = i;

    while ((j > 0U) && (values[j - 1U] > key))
    {
      values[j] = values[j - 1U];
      j--;
    }

    values[j] = key;
  }

  median_value = values[count / 2U];

#if (TJC_WAVE_MEDIAN_SPIKE_ONLY != 0U)
  if (count >= 3U)
  {
    uint32_t left_index = (center_index == 0U) ? 0U : (center_index - 1U);
    uint32_t right_index = ((center_index + 1U) >= total_samples) ?
                           (total_samples - 1U) : (center_index + 1U);
    uint32_t left = AD9226_GetSample(left_index);
    uint32_t right = AD9226_GetSample(right_index);
    uint32_t neighbor_mid = (left + right + 1U) / 2U;

    /* 正常波形点不动，只替换左右邻点接近时出现的孤立尖峰。 */
    if ((TJC_AbsDiffU32(left, right) <=
         TJC_WAVE_MEDIAN_SPIKE_NEIGHBOR_DIFF) &&
        (TJC_AbsDiffU32(center_value, neighbor_mid) >=
         TJC_WAVE_MEDIAN_SPIKE_THRESHOLD))
    {
      return median_value;
    }

    return center_value;
  }
#endif

  return median_value;
#else
  return AD9226_GetSample(sample_index);
#endif
}

static uint32_t TJC_MapWaveSample(uint32_t sample,
                                  uint32_t min_sample,
                                  uint32_t max_sample)
{
  uint32_t vpp = max_sample - min_sample;
  uint32_t y_range = TJC_WAVE_TOP_VALUE - TJC_WAVE_BOTTOM_VALUE;
  uint32_t y_value;

  if (vpp == 0U)
  {
    return TJC_WAVE_BOTTOM_VALUE;
  }

  if (sample < min_sample)
  {
    sample = min_sample;
  }
  else if (sample > max_sample)
  {
    sample = max_sample;
  }

  y_value = TJC_WAVE_BOTTOM_VALUE +
            (uint32_t)((((uint64_t)(sample - min_sample) * y_range) +
                        (vpp / 2U)) / vpp);

  if (y_value > TJC_WAVE_TOP_VALUE)
  {
    y_value = TJC_WAVE_TOP_VALUE;
  }

  return y_value;
}

static uint32_t TJC_AbsDiffU32(uint32_t a, uint32_t b)
{
  return (a >= b) ? (a - b) : (b - a);
}

#if (TJC_WAVE_BIQUAD_ENABLE != 0U)
static void TJC_DesignLowPass(float cutoff,
                              float q,
                              TJC_BiquadCoeff *coeff)
{
  float omega;
  float sin_value;
  float cos_value;
  float alpha;
  float a0;

  if (cutoff < 0.0001f)
  {
    cutoff = 0.0001f;
  }
  else if (cutoff > 0.45f)
  {
    cutoff = 0.45f;
  }

  omega = 2.0f * TJC_PI * cutoff;
  sin_value = sinf(omega);
  cos_value = cosf(omega);
  alpha = sin_value / (2.0f * q);
  a0 = 1.0f + alpha;

  coeff->b0 = ((1.0f - cos_value) * 0.5f) / a0;
  coeff->b1 = (1.0f - cos_value) / a0;
  coeff->b2 = ((1.0f - cos_value) * 0.5f) / a0;
  coeff->a1 = (-2.0f * cos_value) / a0;
  coeff->a2 = (1.0f - alpha) / a0;
}

static void TJC_DesignHighPass(float cutoff,
                               float q,
                               TJC_BiquadCoeff *coeff)
{
  float omega;
  float sin_value;
  float cos_value;
  float alpha;
  float a0;

  if (cutoff < 0.0001f)
  {
    cutoff = 0.0001f;
  }
  else if (cutoff > 0.45f)
  {
    cutoff = 0.45f;
  }

  omega = 2.0f * TJC_PI * cutoff;
  sin_value = sinf(omega);
  cos_value = cosf(omega);
  alpha = sin_value / (2.0f * q);
  a0 = 1.0f + alpha;

  coeff->b0 = ((1.0f + cos_value) * 0.5f) / a0;
  coeff->b1 = -(1.0f + cos_value) / a0;
  coeff->b2 = ((1.0f + cos_value) * 0.5f) / a0;
  coeff->a1 = (-2.0f * cos_value) / a0;
  coeff->a2 = (1.0f - alpha) / a0;
}

static void TJC_ApplyBiquad(float *values,
                            uint32_t count,
                            const TJC_BiquadCoeff *coeff,
                            uint32_t reverse)
{
  float z1 = 0.0f;
  float z2 = 0.0f;

  if ((values == NULL) || (coeff == NULL) || (count == 0U))
  {
    return;
  }

  for (uint32_t n = 0U; n < count; n++)
  {
    uint32_t i = (reverse == 0U) ? n : ((count - 1U) - n);
    float input = values[i];
    float output = (coeff->b0 * input) + z1;

    z1 = (coeff->b1 * input) - (coeff->a1 * output) + z2;
    z2 = (coeff->b2 * input) - (coeff->a2 * output);
    values[i] = output;
  }
}
#endif

static void TJC_ApplyBiquadBandpass(uint8_t *values,
                                    uint32_t count,
                                    uint32_t cycles)
{
#if (TJC_WAVE_BIQUAD_ENABLE != 0U)
  TJC_BiquadCoeff high_pass;
  TJC_BiquadCoeff low_pass;
  uint32_t data_count;
  float mean = 0.0f;
  float low_cut;
  float high_cut;

  if ((values == NULL) || (count < 8U) || (cycles == 0U))
  {
    return;
  }

  data_count = count - 2U;

  for (uint32_t i = 0U; i < data_count; i++)
  {
    mean += (float)values[i + 1U];
  }

  mean /= (float)data_count;

  for (uint32_t i = 0U; i < data_count; i++)
  {
    tjc_wave_filter_work[i] = (float)values[i + 1U] - mean;
  }

  low_cut = ((float)cycles * (float)TJC_WAVE_BIQUAD_LOWCUT_X100) /
            (100.0f * (float)data_count);
  high_cut = ((float)cycles * (float)TJC_WAVE_BIQUAD_HIGHCUT_X100) /
             (100.0f * (float)data_count);

  if (high_cut <= (low_cut * 1.5f))
  {
    high_cut = low_cut * 1.5f;
  }

  TJC_DesignHighPass(low_cut, TJC_WAVE_BIQUAD_Q, &high_pass);
  TJC_DesignLowPass(high_cut, TJC_WAVE_BIQUAD_Q, &low_pass);

  for (uint32_t pass = 0U; pass < TJC_WAVE_BIQUAD_PASSES; pass++)
  {
    TJC_ApplyBiquad(tjc_wave_filter_work, data_count, &high_pass, 0U);
    TJC_ApplyBiquad(tjc_wave_filter_work, data_count, &low_pass, 0U);
    TJC_ApplyBiquad(tjc_wave_filter_work, data_count, &high_pass, 1U);
    TJC_ApplyBiquad(tjc_wave_filter_work, data_count, &low_pass, 1U);
  }

  for (uint32_t i = 0U; i < data_count; i++)
  {
    float value = tjc_wave_filter_work[i] + mean;

    if (value < (float)TJC_WAVE_BOTTOM_VALUE)
    {
      value = (float)TJC_WAVE_BOTTOM_VALUE;
    }
    else if (value > (float)TJC_WAVE_TOP_VALUE)
    {
      value = (float)TJC_WAVE_TOP_VALUE;
    }

    values[i + 1U] = (uint8_t)(value + 0.5f);
  }
#else
  (void)values;
  (void)count;
  (void)cycles;
#endif
}

static void TJC_RemoveWaveGlitches(uint8_t *values, uint32_t count)
{
#if (TJC_WAVE_DEGLITCH_ENABLE != 0U)
  uint32_t fixed_count = 0U;

  if ((values == NULL) || (count < 6U))
  {
    return;
  }

  for (uint32_t pass = 0U; pass < TJC_WAVE_DEGLITCH_PASSES; pass++)
  {
    for (uint32_t i = 2U; (i + 2U) < count; i++)
    {
      uint32_t left = values[i - 1U];
      uint32_t right = values[i + 1U];
      uint32_t middle = (left + right + 1U) / 2U;

      if ((TJC_AbsDiffU32(left, right) <= TJC_WAVE_DEGLITCH_NEIGHBOR_DIFF) &&
          (TJC_AbsDiffU32(values[i], middle) >= TJC_WAVE_DEGLITCH_THRESHOLD))
      {
        values[i] = (uint8_t)middle;
        fixed_count++;
      }
    }

    for (uint32_t i = 2U; (i + 2U) < count; i++)
    {
      uint32_t left = values[i - 1U];

      for (uint32_t run = 2U; run <= TJC_WAVE_DEGLITCH_MAX_RUN; run++)
      {
        uint32_t right_index = i + run;
        uint32_t right;
        uint32_t bridge;
        uint32_t run_is_glitch = 1U;

        if ((right_index + 1U) >= count)
        {
          break;
        }

        right = values[right_index];
        bridge = (left + right + 1U) / 2U;

        if (TJC_AbsDiffU32(left, right) > TJC_WAVE_DEGLITCH_NEIGHBOR_DIFF)
        {
          continue;
        }

        for (uint32_t k = 0U; k < run; k++)
        {
          if (TJC_AbsDiffU32(values[i + k], bridge) < TJC_WAVE_DEGLITCH_THRESHOLD)
          {
            run_is_glitch = 0U;
            break;
          }
        }

        if (run_is_glitch != 0U)
        {
          for (uint32_t k = 0U; k < run; k++)
          {
            uint32_t numerator = ((run - k) * left) + ((k + 1U) * right);
            values[i + k] = (uint8_t)((numerator + (run / 2U)) / (run + 1U));
            fixed_count++;
          }

          i += run - 1U;
          break;
        }
      }
    }
  }

  tjc_wave_glitch_fix_count += fixed_count;
#else
  (void)values;
  (void)count;
#endif
}

/* 显示连续性保护：真实1T/3T波形在500点显示下相邻点不应突然跳几十像素。
 * 这里只限制串口屏显示数组，不参与Upp、Urms、频率和频谱幅值计算。
 */
static void TJC_LimitWaveSlope(uint8_t *values,
                               uint32_t start_index,
                               uint32_t count)
{
#if (TJC_WAVE_SLOPE_LIMIT_ENABLE != 0U)
  uint32_t end_index;

  if ((values == NULL) || (count < 2U) ||
      ((start_index + count) > TJC_WAVE_POINTS))
  {
    return;
  }

  end_index = start_index + count;

  for (uint32_t i = start_index + 1U; i < end_index; i++)
  {
    uint32_t prev = values[i - 1U];
    uint32_t curr = values[i];

    if (curr > (prev + TJC_WAVE_MAX_PIXEL_STEP))
    {
      values[i] = (uint8_t)(prev + TJC_WAVE_MAX_PIXEL_STEP);
      tjc_wave_glitch_fix_count++;
    }
    else if (prev > (curr + TJC_WAVE_MAX_PIXEL_STEP))
    {
      values[i] = (uint8_t)(prev - TJC_WAVE_MAX_PIXEL_STEP);
      tjc_wave_glitch_fix_count++;
    }
  }

  for (uint32_t i = end_index - 1U; i > start_index; i--)
  {
    uint32_t next = values[i];
    uint32_t curr = values[i - 1U];

    if (curr > (next + TJC_WAVE_MAX_PIXEL_STEP))
    {
      values[i - 1U] = (uint8_t)(next + TJC_WAVE_MAX_PIXEL_STEP);
      tjc_wave_glitch_fix_count++;
    }
    else if (next > (curr + TJC_WAVE_MAX_PIXEL_STEP))
    {
      values[i - 1U] = (uint8_t)(next - TJC_WAVE_MAX_PIXEL_STEP);
      tjc_wave_glitch_fix_count++;
    }
  }
#else
  (void)values;
  (void)start_index;
  (void)count;
#endif
}

static void TJC_SoftenWavePixels(uint8_t *values,
                                 uint32_t start_index,
                                 uint32_t count)
{
#if (TJC_WAVE_SOFTEN_ENABLE != 0U)
  uint32_t end_index;

  if ((values == NULL) || (count < 3U) ||
      ((start_index + count) > TJC_WAVE_POINTS))
  {
    return;
  }

  end_index = start_index + count;

  for (uint32_t i = start_index; i < end_index; i++)
  {
    tjc_wave_soften_values[i] = values[i];
  }

  for (uint32_t i = start_index + 1U; (i + 1U) < end_index; i++)
  {
    uint32_t left = values[i - 1U];
    uint32_t curr = values[i];
    uint32_t right = values[i + 1U];
    uint32_t smooth = (left + (curr * 2U) + right + 2U) / 4U;
    uint32_t diff = TJC_AbsDiffU32(curr, smooth);

    if (diff >= TJC_WAVE_SOFTEN_THRESHOLD)
    {
      uint32_t step = (diff > TJC_WAVE_SOFTEN_MAX_STEP) ?
                      TJC_WAVE_SOFTEN_MAX_STEP : diff;

      /* 仅用于显示的小幅修整：去掉细小锯齿，不明显改变原波形。 */
      if (curr > smooth)
      {
        tjc_wave_soften_values[i] = (uint8_t)(curr - step);
      }
      else
      {
        tjc_wave_soften_values[i] = (uint8_t)(curr + step);
      }
    }
  }

  for (uint32_t i = start_index; i < end_index; i++)
  {
    values[i] = tjc_wave_soften_values[i];
  }
#else
  (void)values;
  (void)start_index;
  (void)count;
#endif
}

/* 在频谱图中加入一根谱线。
 * 横坐标由频率映射到波形点序号，纵坐标由幅值映射到s0通道1的数值。
 */
static void TJC_AddSpectrumStem(uint32_t freq_hz,
                                uint32_t amp_mv,
                                uint32_t max_freq_hz,
                                uint32_t max_amp_mv)
{
  uint32_t point;
  uint32_t y_top = TJC_SPECTRUM_TOP_VALUE;
  uint32_t y_range;
  uint32_t y_height;
  uint32_t y_value;
  uint32_t start_point;
  uint32_t end_point;

  if ((freq_hz == 0U) || (amp_mv == 0U) ||
      (max_freq_hz == 0U) || (max_amp_mv == 0U) ||
      (freq_hz > max_freq_hz))
  {
    return;
  }

  if ((y_top > TJC_SPECTRUM_BOTTOM_VALUE) &&
      ((y_top - TJC_SPECTRUM_BOTTOM_VALUE) > TJC_SPECTRUM_TOP_HEADROOM))
  {
    y_top -= TJC_SPECTRUM_TOP_HEADROOM;
  }

  y_range = y_top - TJC_SPECTRUM_BOTTOM_VALUE;

  point = (uint32_t)((((uint64_t)freq_hz * (TJC_WAVE_POINTS - 1U)) +
                      (max_freq_hz / 2U)) / max_freq_hz);
  if (point >= TJC_WAVE_POINTS)
  {
    point = TJC_WAVE_POINTS - 1U;
  }

  y_height = (uint32_t)((((uint64_t)amp_mv * y_range) +
                         (max_amp_mv / 2U)) / max_amp_mv);
  if ((y_height != 0U) && (y_height < TJC_SPECTRUM_MIN_HEIGHT))
  {
    y_height = TJC_SPECTRUM_MIN_HEIGHT;
  }

  y_value = TJC_SPECTRUM_BOTTOM_VALUE + y_height;
  if (y_value > y_top)
  {
    y_value = y_top;
  }

  /* s0通道1用于画频谱图，一个窄脉冲在屏幕上就是一根竖向谱线。 */
  start_point = (point > TJC_SPECTRUM_STEM_HALF_WIDTH) ?
                (point - TJC_SPECTRUM_STEM_HALF_WIDTH) : 0U;
  end_point = point + TJC_SPECTRUM_STEM_HALF_WIDTH;
  if (end_point >= TJC_WAVE_POINTS)
  {
    end_point = TJC_WAVE_POINTS - 1U;
  }

  for (uint32_t i = start_point; i <= end_point; i++)
  {
    if (tjc_spectrum_values[i] < y_value)
    {
      tjc_spectrum_values[i] = (uint8_t)y_value;
    }
  }
}

/* 发送频谱图。
 * 这里不是完整FFT，而是把已识别出的基波、谐波1、谐波2画成定性频谱图。
 * Ua页面横轴最大200kHz，Ub和第三问页面横轴最大500kHz。
 */
static void TJC_SendSpectrum(void)
{
  const AD9226_Measurement *measurement = AD9226_GetMeasurement();
  uint32_t signal_mode = tjc_signal_mode;
  uint32_t max_freq_hz = (signal_mode == TJC_SIGNAL_UA) ?
                         TJC_SPECTRUM_UA_MAX_FREQ_HZ :
                         TJC_SPECTRUM_UB_MAX_FREQ_HZ;
  uint32_t max_amp_mv = measurement->fundamental_amp_mv;

  if (max_amp_mv < measurement->harmonic1_amp_mv)
  {
    max_amp_mv = measurement->harmonic1_amp_mv;
  }
  if (max_amp_mv < measurement->harmonic2_amp_mv)
  {
    max_amp_mv = measurement->harmonic2_amp_mv;
  }

  for (uint32_t i = 0U; i < TJC_WAVE_POINTS; i++)
  {
    tjc_spectrum_values[i] = (uint8_t)TJC_SPECTRUM_BOTTOM_VALUE;
  }

  if ((measurement->measure_valid != 0U) && (max_amp_mv != 0U))
  {
    TJC_AddSpectrumStem(measurement->frequency_hz,
                        measurement->fundamental_amp_mv,
                        max_freq_hz,
                        max_amp_mv);
    TJC_AddSpectrumStem(measurement->harmonic1_freq_hz,
                        measurement->harmonic1_amp_mv,
                        max_freq_hz,
                        max_amp_mv);
    TJC_AddSpectrumStem(measurement->harmonic2_freq_hz,
                        measurement->harmonic2_amp_mv,
                        max_freq_hz,
                        max_amp_mv);
  }

  TJC_SendWaveData(tjc_spectrum_values, TJC_WAVE_POINTS, TJC_SPECTRUM_CHANNEL);
}

/* 发送1T/3T时域波形。
 * 先按测得的周期点数截取1个或3个完整周期，再压缩成屏幕显示点。
 * 起点和终点尽量选同相位峰值，避免把周期外的横线显示出来。
 */
static uint32_t TJC_SendWaveform(void)
{
  const AD9226_Measurement *measurement = AD9226_GetMeasurement();
  uint32_t total_samples = AD9226_TOTAL_SAMPLES;
  uint32_t start_index = measurement->trigger_index;
  uint32_t period_samples;
  uint32_t cycles = tjc_wave_cycles;
  uint32_t expected_display_samples;
  uint32_t display_samples;
  uint32_t wave_points;
  uint32_t active_wave_points;
  uint32_t x_scale_percent;
  uint32_t display_min = AD9226_ADC_MAX_CODE;
  uint32_t display_max = 0U;
  uint32_t value_count = 0U;

  if ((measurement->measure_valid == 0U) ||
      (measurement->period_samples_x1000 == 0U) ||
      (TJC_WAVE_POINTS < 4U))
  {
    return 0U;
  }

  if (cycles < 1U)
  {
    cycles = 1U;
  }
  else if (cycles > 3U)
  {
    cycles = 3U;
  }

  period_samples = (measurement->period_samples_x1000 + 500U) / 1000U;

  if ((period_samples == 0U) || (period_samples >= total_samples))
  {
    return 0U;
  }

  expected_display_samples = period_samples * cycles;
  wave_points = TJC_WAVE_POINTS - 2U;
  active_wave_points = wave_points;

  if ((expected_display_samples == 0U) || (wave_points < 2U))
  {
    return 0U;
  }

  if (TJC_FindPeakStart(start_index,
                        period_samples,
                        expected_display_samples,
                        &start_index) == 0U)
  {
    return 0U;
  }

  /* 起点选稳定峰值后，显示长度直接使用测得周期数对应的连续采样点。
   * 不再二次寻找结束峰值，避免谐波或尖峰让末端峰值找错，导致中间断层。
   */
  if ((start_index + expected_display_samples + 1U) >= total_samples)
  {
    return 0U;
  }
  display_samples = expected_display_samples;

  tjc_source_start_index = start_index;
  tjc_source_samples = display_samples;

  x_scale_percent = (cycles == 1U) ? TJC_WAVE_1T_X_SCALE_PERCENT :
                                    TJC_WAVE_3T_X_SCALE_PERCENT;

  if (x_scale_percent < 100U)
  {
    active_wave_points =
        ((wave_points * x_scale_percent) + 50U) / 100U;

    if (active_wave_points < 2U)
    {
      active_wave_points = 2U;
    }
    else if (active_wave_points > wave_points)
    {
      active_wave_points = wave_points;
    }
  }

  TJC_SendWaveClear(TJC_WAVEFORM_CHANNEL);
  TJC_SendWaveClear(TJC_SPECTRUM_CHANNEL);
  HAL_Delay(TJC_WAVE_TX_PACE_MS);
  tjc_wave_values[value_count++] = (uint8_t)TJC_WAVE_BOUNDARY_VALUE;

  for (uint32_t i = 0U; i <= display_samples; i++)
  {
    uint32_t sample = TJC_GetDisplaySample(start_index, period_samples, i);

    if (sample < display_min)
    {
      display_min = sample;
    }

    if (sample > display_max)
    {
      display_max = sample;
    }
  }

  for (uint32_t point = 0U; point < active_wave_points; point++)
  {
    /* 最后一个波形点与第一个点同相位，再补一个边界值形成竖线收尾。 */
    uint64_t sample_offset_q16 =
        (((uint64_t)point * (uint64_t)display_samples) << 16) /
        (uint64_t)(active_wave_points - 1U);
    uint32_t sample = TJC_GetDisplayFilteredSample(start_index,
                                                   period_samples,
                                                   (uint32_t)sample_offset_q16);
    uint32_t y_value = TJC_MapWaveSample(sample, display_min, display_max);

    tjc_wave_values[value_count++] = (uint8_t)y_value;
  }

  tjc_wave_values[value_count++] = (uint8_t)TJC_WAVE_BOUNDARY_VALUE;
  TJC_ApplyBiquadBandpass(tjc_wave_values, value_count, cycles);
  TJC_RemoveWaveGlitches(tjc_wave_values, value_count);
  TJC_LimitWaveSlope(tjc_wave_values, 1U, active_wave_points);
  TJC_SoftenWavePixels(tjc_wave_values, 1U, active_wave_points);
  TJC_SendWaveData(tjc_wave_values, value_count, TJC_WAVEFORM_CHANNEL);
  TJC_SendSpectrum();

  tjc_send_count++;
  return 1U;
}

/* 发送文本测量值。
 * 同一组AD9226测量结果，按当前页面写入不同控件：
 * Ua页：t4/t5/t6/t11/t7/t0/t13/t12，频率标签t33/t34/t35；
 * Ub页：t17/t21/t18/t22/t19/t20/t23/t24，频率标签t36/t37/t38；
 * 第三问页：t25/t29/t26/t30/t27/t28/t31/t32，频率标签t39/t40/t41。
 */
static void TJC_SendMeasurements(void)
{
  const AD9226_Measurement *measurement;
  uint32_t signal_mode = tjc_signal_mode;

  AD9226_AnalyzeHarmonics();
  measurement = AD9226_GetMeasurement();

  if (signal_mode == TJC_SIGNAL_UB_ANTI_J)
  {
    /* 第三问页面：Upp取滤波后完整Ub波形的最大值减最小值。
     * 合成信号含谐波时，Upp不等于基波幅值的两倍。
     */
    TJC_SendTextValue("t25", measurement->vpp_mv, "mV");
    TJC_SendTextValue("t29", measurement->vrms_mv, "mV");
    TJC_SendTextValue("t26", measurement->frequency_hz, "Hz");
    TJC_SendTextValue("t30", measurement->fundamental_amp_mv, "mV");
    TJC_SendTextValue("t27", measurement->harmonic1_amp_mv, "mV");
    TJC_SendTextValue("t28", measurement->harmonic1_freq_hz, "Hz");
    TJC_SendTextValue("t31", measurement->harmonic2_amp_mv, "mV");
    TJC_SendTextValue("t32", measurement->harmonic2_freq_hz, "Hz");
    TJC_SendFrequencyLabel("t39",
                           measurement->frequency_hz,
                           measurement->fundamental_amp_mv);
    TJC_SendFrequencyLabel("t40",
                           measurement->harmonic1_freq_hz,
                           measurement->harmonic1_amp_mv);
    TJC_SendFrequencyLabel("t41",
                           measurement->harmonic2_freq_hz,
                           measurement->harmonic2_amp_mv);
  }
  else if (signal_mode == TJC_SIGNAL_UB)
  {
    /* Ub峰峰值取完整合成波形的稳健最大值减最小值。 */
    TJC_SendTextValue("t17", measurement->vpp_mv, "mV");
    TJC_SendTextValue("t21", measurement->vrms_mv, "mV");
    TJC_SendTextValue("t18", measurement->frequency_hz, "Hz");
    TJC_SendTextValue("t22", measurement->fundamental_amp_mv, "mV");
    TJC_SendTextValue("t19", measurement->harmonic1_amp_mv, "mV");
    TJC_SendTextValue("t20", measurement->harmonic1_freq_hz, "Hz");
    TJC_SendTextValue("t23", measurement->harmonic2_amp_mv, "mV");
    TJC_SendTextValue("t24", measurement->harmonic2_freq_hz, "Hz");
    TJC_SendFrequencyLabel("t36",
                           measurement->frequency_hz,
                           measurement->fundamental_amp_mv);
    TJC_SendFrequencyLabel("t37",
                           measurement->harmonic1_freq_hz,
                           measurement->harmonic1_amp_mv);
    TJC_SendFrequencyLabel("t38",
                           measurement->harmonic2_freq_hz,
                           measurement->harmonic2_amp_mv);
  }
  else
  {
    /* Ua峰峰值取完整合成波形的稳健最大值减最小值。 */
    TJC_SendTextValue("t4", measurement->vpp_mv, "mV");
    TJC_SendTextValue("t5", measurement->vrms_mv, "mV");
    TJC_SendTextValue("t6", measurement->frequency_hz, "Hz");
    TJC_SendTextValue("t11", measurement->fundamental_amp_mv, "mV");
    TJC_SendTextValue("t7", measurement->harmonic1_amp_mv, "mV");
    TJC_SendTextValue("t0", measurement->harmonic1_freq_hz, "Hz");
    TJC_SendTextValue("t13", measurement->harmonic2_amp_mv, "mV");
    TJC_SendTextValue("t12", measurement->harmonic2_freq_hz, "Hz");
    TJC_SendFrequencyLabel("t33",
                           measurement->frequency_hz,
                           measurement->fundamental_amp_mv);
    TJC_SendFrequencyLabel("t34",
                           measurement->harmonic1_freq_hz,
                           measurement->harmonic1_amp_mv);
    TJC_SendFrequencyLabel("t35",
                           measurement->harmonic2_freq_hz,
                           measurement->harmonic2_amp_mv);
  }
}

/* 频谱区域旁边的频率标签，显示格式为xx.xkHz。
 * 如果某个谐波幅值为0，说明没有识别到该分量，对应标签清空。
 */
  /* 谐波越大，Ua有效值显示补偿越多；纯正弦不补偿，最大只补偿10mV。 */
static void TJC_SendFrequencyLabel(const char *object_name,
                                   uint32_t freq_hz,
                                   uint32_t amp_mv)
{
  char command[40];
  uint32_t freq_x10;
  uint32_t index = 0U;

  index = TJC_AppendString(command, index, object_name);
  index = TJC_AppendString(command, index, ".txt=\"");

  if ((freq_hz != 0U) && (amp_mv != 0U))
  {
    freq_x10 = (freq_hz + 50U) / 100U;
    index = TJC_AppendU32(command, index, freq_x10 / 10U);
    command[index++] = '.';
    command[index++] = (char)('0' + (freq_x10 % 10U));
    index = TJC_AppendString(command, index, "kHz");
  }

  command[index++] = '"';
  TJC_SendCommandBuffer(command, index);
}

/* 清空s0波形控件的指定通道：0为时域波形，1为频谱图。 */
static void TJC_SendWaveClear(uint32_t channel)
{
  char command[16];
  uint32_t index = 0U;

  index = TJC_AppendString(command, index, "cle s0.id,");
  index = TJC_AppendU32(command, index, channel);

  TJC_SendCommandBuffer(command, index);
}

#if (TJC_WAVE_USE_ADDT == 0U)
/* 用add命令向s0波形控件发送单个点：add s0.id,通道,数值。 */
static void TJC_SendWavePoint(uint32_t value, uint32_t channel)
{
  char command[24];
  uint32_t index = 0U;

  if (value > 255U)
  {
    value = 255U;
  }

  index = TJC_AppendString(command, index, "add s0.id,");
  index = TJC_AppendU32(command, index, channel);
  command[index++] = ',';
  index = TJC_AppendU32(command, index, value);

  TJC_SendCommandBuffer(command, index);
}
#endif

/* 发送一组波形/频谱数据。
 * 当前使用逐点add方式，稳定兼容；若以后打开TJC_WAVE_USE_ADDT，可改为批量发送。
 */
static void TJC_SendWaveData(uint8_t *values, uint32_t count, uint32_t channel)
{
  if ((values == NULL) || (count == 0U))
  {
    return;
  }

#if (TJC_WAVE_USE_ADDT != 0U)
  {
    char command[32];
    uint32_t index = 0U;

    index = TJC_AppendString(command, index, "addt s0.id,");
    index = TJC_AppendU32(command, index, channel);
    command[index++] = ',';
    index = TJC_AppendU32(command, index, count);

    TJC_SendCommandBuffer(command, index);
    HAL_Delay(TJC_WAVE_ADDT_READY_DELAY_MS);

    tjc_last_status =
        (uint32_t)HAL_UART_Transmit(tjc_uart, values, (uint16_t)count, 300U);

    if (tjc_last_status != HAL_OK)
    {
      tjc_uart_error_count++;
    }

    HAL_Delay(TJC_WAVE_ADDT_READY_DELAY_MS);
  }
#else
  {
    uint32_t tx_points = 0U;

    for (uint32_t i = 0U; i < count; i++)
    {
      TJC_SendWavePoint(values[i], channel);
      tx_points++;

      if ((TJC_WAVE_TX_PACE_POINTS != 0U) &&
          ((tx_points % TJC_WAVE_TX_PACE_POINTS) == 0U))
      {
        HAL_Delay(TJC_WAVE_TX_PACE_MS);
      }
    }
  }
#endif
}

/* 发送文本控件数值，例如：t4.txt="50mV"。 */
static void TJC_SendTextValue(const char *object_name,
                              uint32_t value,
                              const char *unit)
{
  char command[40];
  uint32_t index = 0U;

  index = TJC_AppendString(command, index, object_name);
  index = TJC_AppendString(command, index, ".txt=\"");
  index = TJC_AppendU32(command, index, value);
  index = TJC_AppendString(command, index, unit);
  command[index++] = '"';

  TJC_SendCommandBuffer(command, index);
}

/* 发送一条不带参数数组的TJC指令，例如page 0、bkcmd=0。 */
static void TJC_SendCommand(const char *command)
{
  char buffer[32];
  uint32_t index = TJC_AppendString(buffer, 0U, command);

  TJC_SendCommandBuffer(buffer, index);
}

/* TJC串口屏每条指令必须以0xFF 0xFF 0xFF结尾。 */
static void TJC_SendCommandBuffer(char *buffer, uint32_t length)
{
  uint8_t end_bytes[3] = {0xFFU, 0xFFU, 0xFFU};

  if (length != 0U)
  {
    tjc_last_status =
        (uint32_t)HAL_UART_Transmit(tjc_uart,
                                    (uint8_t *)buffer,
                                    (uint16_t)length,
                                    50U);

    if (tjc_last_status != HAL_OK)
    {
      tjc_uart_error_count++;
      return;
    }
  }

  tjc_last_status =
      (uint32_t)HAL_UART_Transmit(tjc_uart, end_bytes, sizeof(end_bytes), 50U);

  if (tjc_last_status != HAL_OK)
  {
    tjc_uart_error_count++;
  }
}

/* 向命令缓冲区追加字符串，避免使用sprintf占用较多代码空间。 */
static uint32_t TJC_AppendString(char *buffer, uint32_t index, const char *text)
{
  while (*text != '\0')
  {
    buffer[index++] = *text++;
  }

  return index;
}

/* 向命令缓冲区追加无符号整数，供文本值和add命令使用。 */
static uint32_t TJC_AppendU32(char *buffer, uint32_t index, uint32_t value)
{
  char digits[10];
  uint32_t digit_count = 0U;

  if (value == 0U)
  {
    buffer[index++] = '0';
    return index;
  }

  while ((value != 0U) && (digit_count < sizeof(digits)))
  {
    digits[digit_count++] = (char)('0' + (value % 10U));
    value /= 10U;
  }

  while (digit_count != 0U)
  {
    buffer[index++] = digits[--digit_count];
  }

  return index;
}


/* 串口屏按键发来的1字节命令在这里进入处理函数，然后重新打开接收中断。 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if ((tjc_uart != NULL) && (huart == tjc_uart))
  {
    TJC_HandleRxByte(tjc_rx_byte);
    (void)HAL_UART_Receive_IT(tjc_uart, &tjc_rx_byte, 1U);
  }
}

/* 串口异常后重新打开接收中断，防止一次错误导致后续按键失效。 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if ((tjc_uart != NULL) && (huart == tjc_uart))
  {
    tjc_uart_error_count++;
    (void)HAL_UART_Receive_IT(tjc_uart, &tjc_rx_byte, 1U);
  }
}
