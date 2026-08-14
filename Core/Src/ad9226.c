#include "ad9226.h"

#include "main.h"
#include <math.h>

/* AD9226采样和测量参数。
 * 采样率按当前硬件时钟配置为4MHz；题目中有效信号范围按10kHz~500kHz处理。
 */
#define AD9226_CAPTURE_TIMEOUT_MS 20U
#define AD9226_FAKE_SYNC_ACTIVE_MS 4U
#define AD9226_TRIGGER_MIN_VPP 16U
#define AD9226_TRIGGER_NOT_FOUND 0xFFFFFFFFU
#define AD9226_SAMPLE_RATE_HZ 4000000U
#define AD9226_BASE_MIN_FREQ_HZ 8000U
#define AD9226_UA_BASE_MAX_FREQ_HZ 100000U
#define AD9226_UB_BASE_MAX_FREQ_HZ 250000U
#define AD9226_UA_COMPONENT_MAX_FREQ_HZ 200000U
#define AD9226_UB_COMPONENT_MAX_FREQ_HZ 500000U
#define AD9226_PERIOD_MAX_SAMPLES (AD9226_SAMPLE_RATE_HZ / AD9226_BASE_MIN_FREQ_HZ)
#define AD9226_PERIOD_SCORE_SAMPLES 2048U
#define AD9226_PERIOD_NEAR_BEST_PERCENT 125U
#define AD9226_PERIOD_EDGE_MINIMUM_PERCENT 80U
/* AMDF可能优先找到基波周期的整数倍，例如70kHz在4MHz采样下，
 * 400点恰好等于7个周期，比取整后的57点匹配得更好。
 * 下面两项用于检查并还原这种整数倍周期。
 */
#define AD9226_PERIOD_MAX_DIVIDER 32U
#define AD9226_PERIOD_REPEAT_ERROR_PERCENT 5U
#define AD9226_PERIOD_RISING_LONGER_PERCENT 140U
#define AD9226_PERIOD_RISING_SCORE_PERCENT 125U
#define AD9226_HIGH_FREQ_CORRECT_MIN_HZ 240000U
#define AD9226_HIGH_FREQ_MATCH_PERCENT 18U
#define AD9226_ZERO_CROSS_MIN_PERIODS 4U
#define AD9226_MV_PER_CODE_X1000 4505U
/* 硬件滤波器固定串入同一条10倍前端，LIGHT和ANTI_J使用相同模拟增益。 */
#define AD9226_LIGHT_FRONTEND_GAIN 10U
#define AD9226_ANTI_J_FRONTEND_GAIN 10U
/* Ua/LIGHT、Ub/LIGHT、ANTI_J分开标定。
 * 调某一个宏只影响对应页面和对应项目，避免Ua/Ub互相带偏。
 */
#define AD9226_WAVE_UA_LIGHT_CAL_NUM 248U
#define AD9226_WAVE_UA_LIGHT_CAL_DEN 488U
#define AD9226_WAVE_UB_LIGHT_CAL_NUM 248U 
#define AD9226_WAVE_UB_LIGHT_CAL_DEN 488U
/* 40kHz及以下峰峰值单独补偿。默认等于普通LIGHT标定，给低频端精调用。 */
#define AD9226_VPP_LOW_FREQ_HZ 40000U
#define AD9226_WAVE_UA_LIGHT_LOW_CAL_NUM 248U
#define AD9226_WAVE_UA_LIGHT_LOW_CAL_DEN 488U
#define AD9226_WAVE_UB_LIGHT_LOW_CAL_NUM 248U
#define AD9226_WAVE_UB_LIGHT_LOW_CAL_DEN 488U
#define AD9226_WAVE_ANTI_J_CAL_NUM 248U
#define AD9226_WAVE_ANTI_J_CAL_DEN 488U

#define AD9226_RMS_UA_LIGHT_CAL_NUM 541U
#define AD9226_RMS_UA_LIGHT_CAL_DEN 976U
#define AD9226_RMS_UB_LIGHT_CAL_NUM 479U
#define AD9226_RMS_UB_LIGHT_CAL_DEN 976U
#define AD9226_RMS_ANTI_J_CAL_NUM 479U
#define AD9226_RMS_ANTI_J_CAL_DEN 976U
#define AD9226_FREQ_UA_LIGHT_CAL_NUM 1000U
#define AD9226_FREQ_UA_LIGHT_CAL_DEN 1000U
#define AD9226_FREQ_UB_LIGHT_CAL_NUM 1000U
#define AD9226_FREQ_UB_LIGHT_CAL_DEN 1000U
#define AD9226_FREQ_ANTI_J_CAL_NUM 1000U
#define AD9226_FREQ_ANTI_J_CAL_DEN 1000U

#define AD9226_FUNDAMENTAL_UA_LIGHT_CAL_NUM 890U
#define AD9226_FUNDAMENTAL_UA_LIGHT_CAL_DEN 976U
#define AD9226_FUNDAMENTAL_UB_LIGHT_CAL_NUM 960U
#define AD9226_FUNDAMENTAL_UB_LIGHT_CAL_DEN 976U
#define AD9226_HARMONIC1_UA_LIGHT_CAL_NUM 750U
#define AD9226_HARMONIC1_UA_LIGHT_CAL_DEN 976U
#define AD9226_HARMONIC1_UB_LIGHT_CAL_NUM 750U
#define AD9226_HARMONIC1_UB_LIGHT_CAL_DEN 976U
/* 50kHz基频附近谐波1幅值单独补偿：63mV实际输入时旧显示约5mV。 */
#define AD9226_HARMONIC1_50K_CENTER_HZ 50000U
#define AD9226_HARMONIC1_50K_TOLERANCE_HZ 5000U
#define AD9226_HARMONIC1_UA_LIGHT_50K_CAL_NUM 754U
#define AD9226_HARMONIC1_UA_LIGHT_50K_CAL_DEN 976U
#define AD9226_HARMONIC1_UB_LIGHT_50K_CAL_NUM 859U
#define AD9226_HARMONIC1_UB_LIGHT_50K_CAL_DEN 976U
/* 谐波1幅值两点线性补偿：22->25mV，107->125mV。 */
#define AD9226_HARMONIC1_LIGHT_LINEAR_NUM 20U
#define AD9226_HARMONIC1_LIGHT_LINEAR_DEN 17U
#define AD9226_HARMONIC1_LIGHT_LINEAR_OFFSET_MV 15U
#define AD9226_HARMONIC2_UA_LIGHT_CAL_NUM 867U
#define AD9226_HARMONIC2_UA_LIGHT_CAL_DEN 976U
#define AD9226_HARMONIC2_UB_LIGHT_CAL_NUM 867U
#define AD9226_HARMONIC2_UB_LIGHT_CAL_DEN 976U
#define AD9226_HARMONIC1_LIGHT_OUTPUT_CAL_NUM 65U
#define AD9226_HARMONIC1_LIGHT_OUTPUT_CAL_DEN 43U
#define AD9226_HARMONIC2_LIGHT_OUTPUT_CAL_NUM 50U
#define AD9226_HARMONIC2_LIGHT_OUTPUT_CAL_DEN 34U
#define AD9226_FUNDAMENTAL_ANTI_J_CAL_NUM 960U
#define AD9226_FUNDAMENTAL_ANTI_J_CAL_DEN 976U
#define AD9226_HARMONIC1_ANTI_J_CAL_NUM 933U
#define AD9226_HARMONIC1_ANTI_J_CAL_DEN 976U
#define AD9226_HARMONIC1_ANTI_J_50K_CAL_NUM 859U
#define AD9226_HARMONIC1_ANTI_J_50K_CAL_DEN 976U
#define AD9226_HARMONIC1_ANTI_J_LINEAR_NUM 20U
#define AD9226_HARMONIC1_ANTI_J_LINEAR_DEN 17U
#define AD9226_HARMONIC1_ANTI_J_LINEAR_OFFSET_MV 15U
#define AD9226_HARMONIC2_ANTI_J_CAL_NUM 867U
#define AD9226_HARMONIC2_ANTI_J_CAL_DEN 976U
#define AD9226_HARMONIC_MAX_ORDER 50U
#define AD9226_HARMONIC_ANALYSIS_MAX_CYCLES 3U
#define AD9226_HARMONIC_FIT_MAX_COMPONENTS 3U
#define AD9226_HARMONIC_FIT_MAX_COEFFS \
  (1U + (AD9226_HARMONIC_FIT_MAX_COMPONENTS * 2U))
#define AD9226_HARMONIC_MIN_MV 3U
#define AD9226_COMPONENT_FREQ_TOLERANCE_HZ 2000U
#define AD9226_SPIKE_FILTER_THRESHOLD 24U
#define AD9226_SPIKE_FILTER_NEIGHBOR_DIFF 12U
/* Upp统计时忽略两端少量异常样本。 */
#define AD9226_VPP_TRIM_SAMPLES 8U
/* 第三问专用线性相位FIR：0~500kHz近似无衰减，1MHz处约衰减53dB。 */
#define AD9226_ANTI_J_FIR_TAPS 33U
#define AD9226_PI 3.14159265358979323846f

#define AD9226_FAKE_SYNC_HSYNC_PIN GPIO_PIN_0
#define AD9226_FAKE_SYNC_HSYNC_PORT GPIOB
#define AD9226_FAKE_SYNC_VSYNC_PIN GPIO_PIN_1
#define AD9226_FAKE_SYNC_VSYNC_PORT GPIOB

static DCMI_HandleTypeDef *ad9226_dcmi;
/* DCMI+DMA采回来的原始数据，一个32位字里存两个12位采样点。 */
static volatile uint32_t ad9226_raw_words[AD9226_CAPTURE_WORDS];
/* 滤波后的采样数组，后续Upp/RMS/基频/谐波/波形显示都从这里取数。 */
static uint16_t ad9226_filtered_samples[AD9226_TOTAL_SAMPLES];
/* 12位ADC码值直方图，用于稳健地提取上下峰值。 */
static uint16_t ad9226_sample_histogram[AD9226_ADC_MAX_CODE + 1U];
/* 33阶Hamming窗低通系数，采样率4MHz，截止频率750kHz。 */
static const float ad9226_anti_j_fir[AD9226_ANTI_J_FIR_TAPS] =
{
  0.000000000f, -0.001745102f, -0.001852709f,  0.001478895f,
  0.005706995f,  0.003155937f, -0.008208043f, -0.014741068f,
  0.000000000f,  0.026507812f,  0.026912985f, -0.019419502f,
 -0.068989889f, -0.037529064f,  0.108810202f,  0.292047765f,
  0.375729571f,  0.292047765f,  0.108810202f, -0.037529064f,
 -0.068989889f, -0.019419502f,  0.026912985f,  0.026507812f,
  0.000000000f, -0.014741068f, -0.008208043f,  0.003155937f,
  0.005706995f,  0.001478895f, -0.001852709f, -0.001745102f,
  0.000000000f
};
static volatile uint32_t ad9226_capture_done;
static volatile uint32_t ad9226_capture_ok;
static volatile uint32_t ad9226_capture_start_tick;
static uint32_t ad9226_restart_pending;
static volatile AD9226_SignalMode ad9226_signal_mode = AD9226_SIGNAL_UA;
static volatile AD9226_FilterMode ad9226_filter_mode = AD9226_FILTER_LIGHT;
/* 保存当前测量帧真正使用的信号类型，供该帧选择对应标定。 */
static AD9226_SignalMode ad9226_frame_signal_mode = AD9226_SIGNAL_UA;
/* 保存当前测量帧真正使用的滤波模式，供该帧选择对应标定。 */
static AD9226_FilterMode ad9226_frame_filter_mode = AD9226_FILTER_LIGHT;
static uint32_t ad9226_filter_ready;
static uint64_t ad9226_period_scores[AD9226_PERIOD_MAX_SAMPLES + 1U];
static AD9226_Measurement ad9226_measurement;
static AD9226_Status ad9226_status;

static void AD9226_StartCapture(void);
static void AD9226_AnalyzeBuffer(void);
static void AD9226_FakeSyncGPIOInit(void);
static void AD9226_GenerateFakeFrameSync(void);
static void AD9226_StopCapture(uint32_t abort_dma);
static void AD9226_DmaCompleteCallback(DMA_HandleTypeDef *hdma);
static void AD9226_CheckCaptureTimeout(void);
static uint32_t AD9226_IntegerSqrt64(uint64_t value);
static uint32_t AD9226_CalcFrameRmsCodeX1000(uint32_t mean_sample);
static uint32_t AD9226_GetFrontendGain(void);
static uint32_t AD9226_ApplyWaveCalibration(uint32_t value_mv);
static uint32_t AD9226_ApplyRmsCalibration(uint32_t value_mv);
static uint64_t AD9226_ApplyFrequencyCalibrationMilliHz(
    uint64_t frequency_milli_hz);
static uint32_t AD9226_ApplyFundamentalAmpCalibration(uint32_t value_mv);
static uint32_t AD9226_ApplyHarmonic1AmpCalibration(uint32_t value_mv);
static uint32_t AD9226_ApplyHarmonic1LightLinearCompensation(
    uint32_t value_mv);
static uint32_t AD9226_ApplyHarmonic1AntiJLinearCompensation(
    uint32_t value_mv);
static uint32_t AD9226_ApplyHarmonic2AmpCalibration(uint32_t value_mv);
static uint32_t AD9226_InterpolateScalePermille(
    uint32_t frequency_hz,
    const uint32_t *frequency_points,
    const uint16_t *scale_points,
    uint32_t point_count);
static void AD9226_ApplyLightCompositeAmpCompensation(void);
static void AD9226_ApplyLightHarmonicOutputCalibration(void);
static void AD9226_ApplyAntiJCompositeAmpCompensation(void);
static void AD9226_FindRobustRange(uint32_t *min_value, uint32_t *max_value);
static uint32_t AD9226_InterpolateVppX1000(uint32_t min_value,
                                           uint32_t max_value);
static void AD9226_ClearMeasurement(void);
static uint32_t AD9226_GetBaseMaxFreqHz(void);
static uint32_t AD9226_GetComponentMaxFreqHz(void);
static uint32_t AD9226_GetMinPeriodSamples(void);
static uint32_t AD9226_GetRawSample(uint32_t sample_index);
static void AD9226_ApplyFilter(void);
static void AD9226_CopyRawToFiltered(void);
static void AD9226_RemoveSpikes(void);
static void AD9226_ApplyAntiJLowPass(void);
static uint32_t AD9226_FindRisingTrigger(uint32_t level, uint32_t hysteresis);
static void AD9226_MeasurePeriodAndFrequency(uint32_t level, uint32_t hysteresis);
static uint32_t AD9226_EstimatePeriodAmdfX1000(void);
static uint32_t AD9226_RefineFundamentalPeriodX1000(
    uint32_t period_samples_x1000);
static uint32_t AD9226_EstimateRisingPeriodX1000(uint32_t level,
                                                 uint32_t hysteresis);
static uint32_t AD9226_CorrectShortPeriodWithRisingEdge(
    uint32_t period_samples_x1000,
    uint32_t level,
    uint32_t hysteresis);
/* AMDF偶发会把平滑低频正弦的小延时误当成周期。
 * 上升沿测得的周期如果明显更长，并且整段重复性更好，就用上升沿周期纠正。
 */
/* AMDF偶发会把平滑低频正弦的小延时误当成周期。
 * 上升沿测得的周期如果明显更长，并且整段重复性更好，就用上升沿周期纠正。
 */
static uint32_t AD9226_CorrectHighFreqPeriodX1000(uint32_t period_samples_x1000,
                                                  uint32_t level,
                                                  uint32_t hysteresis);
static uint32_t AD9226_IsPeriodClose(uint32_t a_x1000,
                                     uint32_t b_x1000,
                                     uint32_t percent);
static uint64_t AD9226_CalcAmdfScore(uint32_t lag, uint32_t sample_count);
static uint64_t AD9226_CalcFractionalAmdfScore(
    uint32_t lag_samples_x1000,
    uint32_t sample_count);
static uint32_t AD9226_CalcHarmonicAmpMv(uint32_t order,
                                         uint32_t start_index,
                                         uint32_t period_samples,
                                         uint32_t period_samples_x1000);
static uint32_t AD9226_CalcHarmonicSetAmpMv(
    uint32_t start_index,
    uint32_t period_samples,
    uint32_t period_samples_x1000,
    uint32_t harmonic1_order,
    uint32_t harmonic2_order,
    uint32_t *fundamental_amp_mv,
    uint32_t *harmonic1_amp_mv,
    uint32_t *harmonic2_amp_mv);
static void AD9226_UpdateRmsFromComponentAmps(void);
static uint32_t AD9226_ConvertAmplitudeCodeToMv(float amplitude_code);

void AD9226_Init(DCMI_HandleTypeDef *hdcmi)
{
  ad9226_dcmi = hdcmi;
  ad9226_signal_mode = AD9226_SIGNAL_UA;
  ad9226_filter_mode = AD9226_FILTER_LIGHT;
  ad9226_frame_signal_mode = AD9226_SIGNAL_UA;
  ad9226_frame_filter_mode = AD9226_FILTER_LIGHT;
  ad9226_filter_ready = 0U;
  AD9226_ClearMeasurement();
  AD9226_FakeSyncGPIOInit();
  AD9226_StartCapture();
}

/* 切换数字滤波模式。
 * LIGHT用于前两问；ANTI_J用于第三问Ub+uJ抗1MHz单频干扰。
 */
/* 切换题目中的被测对象。Ua基频最高100kHz，Ub/Ub+uJ基频最高250kHz。 */
void AD9226_SetSignalMode(AD9226_SignalMode mode)
{
  if ((mode != AD9226_SIGNAL_UA) && (mode != AD9226_SIGNAL_UB))
  {
    mode = AD9226_SIGNAL_UA;
  }

  ad9226_signal_mode = mode;
}

AD9226_SignalMode AD9226_GetSignalMode(void)
{
  return ad9226_signal_mode;
}

static uint32_t AD9226_GetBaseMaxFreqHz(void)
{
  return (ad9226_frame_signal_mode == AD9226_SIGNAL_UA) ?
         AD9226_UA_BASE_MAX_FREQ_HZ :
         AD9226_UB_BASE_MAX_FREQ_HZ;
}

static uint32_t AD9226_GetComponentMaxFreqHz(void)
{
  return (ad9226_frame_signal_mode == AD9226_SIGNAL_UA) ?
         AD9226_UA_COMPONENT_MAX_FREQ_HZ :
         AD9226_UB_COMPONENT_MAX_FREQ_HZ;
}

static uint32_t AD9226_GetMinPeriodSamples(void)
{
  uint32_t max_freq_hz = AD9226_GetBaseMaxFreqHz();

  return (AD9226_SAMPLE_RATE_HZ + max_freq_hz - 1U) / max_freq_hz;
}

void AD9226_SetFilterMode(AD9226_FilterMode mode)
{
  if ((mode != AD9226_FILTER_NONE) &&
      (mode != AD9226_FILTER_LIGHT) &&
      (mode != AD9226_FILTER_ANTI_J))
  {
    mode = AD9226_FILTER_LIGHT;
  }

  ad9226_filter_mode = mode;
}

AD9226_FilterMode AD9226_GetFilterMode(void)
{
  return ad9226_filter_mode;
}

/* AD9226主处理函数。
 * DMA一帧采集完成后，先滤波并计算参数，再通知主循环刷新串口屏。
 */
uint32_t AD9226_Process(void)
{
  if (ad9226_dcmi == NULL)
  {
    return 0U;
  }

  /* 显示当前帧期间先不覆盖DMA缓存，等串口屏刷新完再启动下一帧采集。 */
  if (ad9226_restart_pending != 0U)
  {
    ad9226_restart_pending = 0U;
    AD9226_StartCapture();
    return 0U;
  }

  ad9226_status.otr_state =
      (uint32_t)HAL_GPIO_ReadPin(AD9226_OTR_GPIO_Port, AD9226_OTR_Pin);

  if (ad9226_dcmi->DMA_Handle != NULL)
  {
    ad9226_status.dma_remaining =
        __HAL_DMA_GET_COUNTER(ad9226_dcmi->DMA_Handle);
  }

  AD9226_CheckCaptureTimeout();

  if (ad9226_capture_done != 0U)
  {
    if (ad9226_capture_ok != 0U)
    {
      AD9226_AnalyzeBuffer();
      ad9226_restart_pending = 1U;
      return 1U;
    }

    AD9226_StartCapture();
  }

  return 0U;
}

/* 统一采样读取接口。
 * 滤波完成后返回filtered_samples[]；滤波未完成时才返回原始DMA数据。
 */
uint32_t AD9226_GetSample(uint32_t sample_index)
{
  if (sample_index >= AD9226_TOTAL_SAMPLES)
  {
    return 0U;
  }

  if (ad9226_filter_ready != 0U)
  {
    return ad9226_filtered_samples[sample_index];
  }

  return AD9226_GetRawSample(sample_index);
}

/* 从DMA原始32位数据中拆出一个12位AD9226采样值。 */
static uint32_t AD9226_GetRawSample(uint32_t sample_index)
{
  uint32_t word;

  if (sample_index >= AD9226_TOTAL_SAMPLES)
  {
    return 0U;
  }

  word = ad9226_raw_words[sample_index / AD9226_SAMPLES_PER_WORD];

  if ((sample_index & 1U) == 0U)
  {
    return word & AD9226_ADC_MAX_CODE;
  }

  return (word >> 16) & AD9226_ADC_MAX_CODE;
}

const AD9226_Measurement *AD9226_GetMeasurement(void)
{
  return &ad9226_measurement;
}

const AD9226_Status *AD9226_GetStatus(void)
{
  return &ad9226_status;
}

/* 启动一次DCMI快照采集，DMA把AD9226并口数据搬到ad9226_raw_words[]。 */
static void AD9226_StartCapture(void)
{
  if (ad9226_dcmi == NULL)
  {
    return;
  }

  ad9226_capture_done = 0U;
  ad9226_capture_ok = 0U;
  ad9226_filter_ready = 0U;
  ad9226_status.dma_remaining = AD9226_CAPTURE_WORDS;
  ad9226_capture_start_tick = HAL_GetTick();

  ad9226_status.start_status =
      (uint32_t)HAL_DCMI_Start_DMA(ad9226_dcmi,
                                   DCMI_MODE_SNAPSHOT,
                                   (uint32_t)ad9226_raw_words,
                                   AD9226_CAPTURE_WORDS);

  if (ad9226_status.start_status != HAL_OK)
  {
    ad9226_status.last_error = ad9226_dcmi->ErrorCode;
    ad9226_status.error_count++;
    return;
  }

  ad9226_dcmi->ErrorCode = HAL_DCMI_ERROR_NONE;
  __HAL_DCMI_CLEAR_FLAG(ad9226_dcmi, DCMI_FLAG_FRAMERI | DCMI_FLAG_OVRRI |
                                     DCMI_FLAG_ERRRI | DCMI_FLAG_VSYNCRI |
                                     DCMI_FLAG_LINERI);
  __HAL_DCMI_ENABLE_IT(ad9226_dcmi, DCMI_IT_LINE | DCMI_IT_VSYNC |
                                    DCMI_IT_ERR | DCMI_IT_OVR);
  ad9226_dcmi->DMA_Handle->XferCpltCallback = AD9226_DmaCompleteCallback;
  AD9226_GenerateFakeFrameSync();
}

/* 分析一帧采样数据：
 * 先按当前模式滤波，再计算峰峰值、有效值、触发点、基频等基础参数。
 */
static void AD9226_AnalyzeBuffer(void)
{
  uint32_t min_value = AD9226_ADC_MAX_CODE;
  uint32_t max_value = 0U;
  uint64_t sample_sum = 0ULL;
  uint32_t mean_sample;
  uint32_t rms_code_x1000;
  uint32_t vpp_code_x1000;

  AD9226_ApplyFilter();

  for (uint32_t code = 0U; code <= AD9226_ADC_MAX_CODE; code++)
  {
    ad9226_sample_histogram[code] = 0U;
  }

  /* 第一次遍历建立码值直方图并求平均值。 */
  for (uint32_t i = 0U; i < AD9226_TOTAL_SAMPLES; i++)
  {
    uint32_t sample = AD9226_GetSample(i);

    sample_sum += sample;
    ad9226_sample_histogram[sample]++;
    if (sample < min_value)
    {
      min_value = sample;
    }
    if (sample > max_value)
    {
      max_value = sample;
    }
  }

  /* 去掉极少量最高/最低异常点，避免单点尖峰控制Upp和波形纵向量程。 */
  AD9226_FindRobustRange(&min_value, &max_value);

  mean_sample = (uint32_t)((sample_sum + (AD9226_TOTAL_SAMPLES / 2U)) /
                           AD9226_TOTAL_SAMPLES);
  rms_code_x1000 = AD9226_CalcFrameRmsCodeX1000(mean_sample);
  vpp_code_x1000 = AD9226_InterpolateVppX1000(min_value, max_value);

  ad9226_measurement.min_sample = min_value;
  ad9226_measurement.max_sample = max_value;
  ad9226_measurement.vpp_sample = max_value - min_value;
  ad9226_measurement.vpp_mv =
      (uint32_t)((((uint64_t)vpp_code_x1000 *
                   AD9226_MV_PER_CODE_X1000) + 500000ULL) / 1000000ULL);
  {
    uint32_t frontend_gain = AD9226_GetFrontendGain();

    ad9226_measurement.vpp_mv =
        (ad9226_measurement.vpp_mv + (frontend_gain / 2U)) /
        frontend_gain;
  }
  ad9226_measurement.vrms_mv =
      (uint32_t)((((uint64_t)rms_code_x1000 *
                   AD9226_MV_PER_CODE_X1000) + 500000ULL) / 1000000ULL);
  {
    uint32_t frontend_gain = AD9226_GetFrontendGain();

    ad9226_measurement.vrms_mv =
        (ad9226_measurement.vrms_mv + (frontend_gain / 2U)) /
        frontend_gain;
  }
  ad9226_measurement.vrms_mv =
      AD9226_ApplyRmsCalibration(ad9226_measurement.vrms_mv);
  ad9226_measurement.trigger_level = (min_value + max_value) / 2U;

  if (ad9226_measurement.vpp_sample >= AD9226_TRIGGER_MIN_VPP)
  {
    uint32_t hysteresis = ad9226_measurement.vpp_sample / 16U;
    uint32_t trigger_index;

    if (hysteresis < 2U)
    {
      hysteresis = 2U;
    }

    ad9226_measurement.measure_hysteresis = hysteresis;
    trigger_index = AD9226_FindRisingTrigger(
        ad9226_measurement.trigger_level, hysteresis);

    if (trigger_index != AD9226_TRIGGER_NOT_FOUND)
    {
      ad9226_measurement.trigger_index = trigger_index;
      ad9226_status.trigger_found_count++;
    }
    else
    {
      ad9226_measurement.trigger_index = 0U;
      ad9226_status.trigger_missed_count++;
    }

    /* 基频用AMDF估计，不依赖简单过零，谐波较多时更稳定。 */
    AD9226_MeasurePeriodAndFrequency(ad9226_measurement.trigger_level,
                                     hysteresis);

    ad9226_measurement.vpp_mv =
        AD9226_ApplyWaveCalibration(ad9226_measurement.vpp_mv);
  }
  else
  {
    ad9226_measurement.trigger_index = 0U;
    ad9226_measurement.measure_hysteresis = 0U;
    AD9226_ClearMeasurement();
    ad9226_measurement.vpp_mv =
        AD9226_ApplyWaveCalibration(ad9226_measurement.vpp_mv);
    ad9226_status.trigger_missed_count++;
  }
}

static void AD9226_FakeSyncGPIOInit(void)
{
  GPIO_InitTypeDef gpio = {0};

  __HAL_RCC_GPIOB_CLK_ENABLE();
  HAL_GPIO_WritePin(AD9226_FAKE_SYNC_HSYNC_PORT,
                    AD9226_FAKE_SYNC_HSYNC_PIN,
                    GPIO_PIN_RESET);
  HAL_GPIO_WritePin(AD9226_FAKE_SYNC_VSYNC_PORT,
                    AD9226_FAKE_SYNC_VSYNC_PIN,
                    GPIO_PIN_RESET);

  gpio.Pin = AD9226_FAKE_SYNC_HSYNC_PIN | AD9226_FAKE_SYNC_VSYNC_PIN;
  gpio.Mode = GPIO_MODE_OUTPUT_PP;
  gpio.Pull = GPIO_NOPULL;
  gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  HAL_GPIO_Init(GPIOB, &gpio);
}

static void AD9226_GenerateFakeFrameSync(void)
{
  HAL_GPIO_WritePin(AD9226_FAKE_SYNC_HSYNC_PORT,
                    AD9226_FAKE_SYNC_HSYNC_PIN,
                    GPIO_PIN_RESET);
  HAL_GPIO_WritePin(AD9226_FAKE_SYNC_VSYNC_PORT,
                    AD9226_FAKE_SYNC_VSYNC_PIN,
                    GPIO_PIN_RESET);
  HAL_Delay(1U);

  HAL_GPIO_WritePin(AD9226_FAKE_SYNC_VSYNC_PORT,
                    AD9226_FAKE_SYNC_VSYNC_PIN,
                    GPIO_PIN_SET);
  HAL_GPIO_WritePin(AD9226_FAKE_SYNC_HSYNC_PORT,
                    AD9226_FAKE_SYNC_HSYNC_PIN,
                    GPIO_PIN_SET);
  HAL_Delay(AD9226_FAKE_SYNC_ACTIVE_MS);

  HAL_GPIO_WritePin(AD9226_FAKE_SYNC_HSYNC_PORT,
                    AD9226_FAKE_SYNC_HSYNC_PIN,
                    GPIO_PIN_RESET);
  HAL_GPIO_WritePin(AD9226_FAKE_SYNC_VSYNC_PORT,
                    AD9226_FAKE_SYNC_VSYNC_PIN,
                    GPIO_PIN_RESET);
  HAL_Delay(1U);

  if ((ad9226_dcmi->DMA_Handle != NULL) && (ad9226_capture_done == 0U))
  {
    ad9226_status.dma_remaining =
        __HAL_DMA_GET_COUNTER(ad9226_dcmi->DMA_Handle);

    if (ad9226_status.dma_remaining == 0U)
    {
      AD9226_StopCapture(0U);
      ad9226_dcmi->ErrorCode = HAL_DCMI_ERROR_NONE;
      ad9226_status.last_error = HAL_DCMI_ERROR_NONE;
      ad9226_capture_ok = 1U;
      ad9226_status.frame_count++;
      ad9226_capture_done = 1U;
    }
  }

  ad9226_status.fake_sync_count++;
}

static void AD9226_StopCapture(uint32_t abort_dma)
{
  HAL_GPIO_WritePin(AD9226_FAKE_SYNC_HSYNC_PORT,
                    AD9226_FAKE_SYNC_HSYNC_PIN,
                    GPIO_PIN_RESET);
  HAL_GPIO_WritePin(AD9226_FAKE_SYNC_VSYNC_PORT,
                    AD9226_FAKE_SYNC_VSYNC_PIN,
                    GPIO_PIN_RESET);

  ad9226_dcmi->Instance->CR &= ~DCMI_CR_CAPTURE;
  __HAL_DCMI_DISABLE(ad9226_dcmi);
  __HAL_DCMI_DISABLE_IT(ad9226_dcmi, DCMI_IT_LINE | DCMI_IT_VSYNC |
                                     DCMI_IT_ERR | DCMI_IT_OVR |
                                     DCMI_IT_FRAME);
  __HAL_DCMI_CLEAR_FLAG(ad9226_dcmi, DCMI_FLAG_FRAMERI | DCMI_FLAG_OVRRI |
                                     DCMI_FLAG_ERRRI | DCMI_FLAG_VSYNCRI |
                                     DCMI_FLAG_LINERI);

  if ((abort_dma != 0U) && (ad9226_dcmi->DMA_Handle != NULL))
  {
    (void)HAL_DMA_Abort(ad9226_dcmi->DMA_Handle);
  }

  ad9226_dcmi->State = HAL_DCMI_STATE_READY;
}

static void AD9226_DmaCompleteCallback(DMA_HandleTypeDef *hdma)
{
  if ((ad9226_dcmi != NULL) && (hdma == ad9226_dcmi->DMA_Handle))
  {
    AD9226_StopCapture(0U);
    ad9226_status.dma_remaining = 0U;
    ad9226_status.dma_complete_count++;
    ad9226_dcmi->ErrorCode = HAL_DCMI_ERROR_NONE;
    ad9226_status.last_error = HAL_DCMI_ERROR_NONE;
    ad9226_capture_ok = 1U;
    ad9226_status.frame_count++;
    ad9226_capture_done = 1U;
  }
}

static void AD9226_CheckCaptureTimeout(void)
{
  if ((ad9226_capture_done == 0U) &&
      (ad9226_status.start_status == HAL_OK) &&
      ((HAL_GetTick() - ad9226_capture_start_tick) >=
       AD9226_CAPTURE_TIMEOUT_MS))
  {
    if (ad9226_dcmi->DMA_Handle != NULL)
    {
      ad9226_status.dma_remaining =
          __HAL_DMA_GET_COUNTER(ad9226_dcmi->DMA_Handle);
    }

    AD9226_StopCapture(1U);
    ad9226_status.fake_sync_timeout_count++;
    ad9226_status.last_error = HAL_DCMI_ERROR_TIMEOUT;
    ad9226_status.error_count++;
    ad9226_capture_ok = 0U;
    ad9226_capture_done = 1U;
  }
}

static uint32_t AD9226_IntegerSqrt64(uint64_t value)
{
  uint64_t result = 0ULL;
  uint64_t bit = 1ULL << 62;

  while (bit > value)
  {
    bit >>= 2;
  }

  while (bit != 0ULL)
  {
    if (value >= (result + bit))
    {
      value -= result + bit;
      result = (result >> 1) + bit;
    }
    else
    {
      result >>= 1;
    }
    bit >>= 2;
  }

  return (uint32_t)result;
}

/* 有效值计算：使用当前滤波模式下的整帧采样点。
 * 先减去整帧平均值去掉直流偏置，再对全部AD9226_TOTAL_SAMPLES点求RMS。
 */
static uint32_t AD9226_CalcFrameRmsCodeX1000(uint32_t mean_sample)
{
  uint64_t square_sum = 0ULL;
  uint64_t mean_square_x1000000;

  for (uint32_t i = 0U; i < AD9226_TOTAL_SAMPLES; i++)
  {
    int32_t diff = (int32_t)AD9226_GetSample(i) - (int32_t)mean_sample;

    square_sum += (uint64_t)(diff * diff);
  }

  mean_square_x1000000 =
      ((square_sum * 1000000ULL) + (AD9226_TOTAL_SAMPLES / 2U)) /
      AD9226_TOTAL_SAMPLES;

  return AD9226_IntegerSqrt64(mean_square_x1000000);
}

/* 峰峰值校准：只处理整体波形的Upp。 */
static uint32_t AD9226_ApplyCalibrationRatioU32(uint32_t value,
                                                uint32_t cal_num,
                                                uint32_t cal_den)
{
  if (cal_den == 0U)
  {
    return value;
  }

  return (uint32_t)((((uint64_t)value * cal_num) +
                     (cal_den / 2U)) / cal_den);
}

static uint64_t AD9226_ApplyCalibrationRatioU64(uint64_t value,
                                                uint32_t cal_num,
                                                uint32_t cal_den)
{
  if (cal_den == 0U)
  {
    return value;
  }

  return (((value * cal_num) + (cal_den / 2U)) / cal_den);
}

static uint32_t AD9226_ApplyWaveCalibration(uint32_t value_mv)
{
  uint32_t cal_num;
  uint32_t cal_den;

  if (ad9226_frame_filter_mode == AD9226_FILTER_ANTI_J)
  {
    cal_num = AD9226_WAVE_ANTI_J_CAL_NUM;
    cal_den = AD9226_WAVE_ANTI_J_CAL_DEN;
  }
  else
  {
    if (ad9226_frame_signal_mode == AD9226_SIGNAL_UA)
    {
      if ((ad9226_measurement.frequency_hz != 0U) &&
          (ad9226_measurement.frequency_hz <= AD9226_VPP_LOW_FREQ_HZ))
      {
        cal_num = AD9226_WAVE_UA_LIGHT_LOW_CAL_NUM;
        cal_den = AD9226_WAVE_UA_LIGHT_LOW_CAL_DEN;
      }
      else
      {
        cal_num = AD9226_WAVE_UA_LIGHT_CAL_NUM;
        cal_den = AD9226_WAVE_UA_LIGHT_CAL_DEN;
      }
    }
    else
    {
      if ((ad9226_measurement.frequency_hz != 0U) &&
          (ad9226_measurement.frequency_hz <= AD9226_VPP_LOW_FREQ_HZ))
      {
        cal_num = AD9226_WAVE_UB_LIGHT_LOW_CAL_NUM;
        cal_den = AD9226_WAVE_UB_LIGHT_LOW_CAL_DEN;
      }
      else
      {
        cal_num = AD9226_WAVE_UB_LIGHT_CAL_NUM;
        cal_den = AD9226_WAVE_UB_LIGHT_CAL_DEN;
      }
    }
  }

  return AD9226_ApplyCalibrationRatioU32(value_mv, cal_num, cal_den);
}

/* 根据当前帧的模式选择实际前端增益。 */
static uint32_t AD9226_GetFrontendGain(void)
{
  return (ad9226_frame_filter_mode == AD9226_FILTER_ANTI_J) ?
         AD9226_ANTI_J_FRONTEND_GAIN :
         AD9226_LIGHT_FRONTEND_GAIN;
}

/* 有效值校准：只处理去直流后的交流RMS。 */
static uint32_t AD9226_ApplyRmsCalibration(uint32_t value_mv)
{
  uint32_t cal_num;
  uint32_t cal_den;

  if (ad9226_frame_filter_mode == AD9226_FILTER_ANTI_J)
  {
    cal_num = AD9226_RMS_ANTI_J_CAL_NUM;
    cal_den = AD9226_RMS_ANTI_J_CAL_DEN;
  }
  else if (ad9226_frame_signal_mode == AD9226_SIGNAL_UA)
  {
    cal_num = AD9226_RMS_UA_LIGHT_CAL_NUM;
    cal_den = AD9226_RMS_UA_LIGHT_CAL_DEN;
  }
  else
  {
    cal_num = AD9226_RMS_UB_LIGHT_CAL_NUM;
    cal_den = AD9226_RMS_UB_LIGHT_CAL_DEN;
  }

  return AD9226_ApplyCalibrationRatioU32(value_mv, cal_num, cal_den);
}

/* 频率显示独立校准，单位为mHz，避免Hz整数提前舍入。 */
static uint64_t AD9226_ApplyFrequencyCalibrationMilliHz(
    uint64_t frequency_milli_hz)
{
  uint32_t cal_num;
  uint32_t cal_den;

  if (ad9226_frame_filter_mode == AD9226_FILTER_ANTI_J)
  {
    cal_num = AD9226_FREQ_ANTI_J_CAL_NUM;
    cal_den = AD9226_FREQ_ANTI_J_CAL_DEN;
  }
  else if (ad9226_frame_signal_mode == AD9226_SIGNAL_UA)
  {
    cal_num = AD9226_FREQ_UA_LIGHT_CAL_NUM;
    cal_den = AD9226_FREQ_UA_LIGHT_CAL_DEN;
  }
  else
  {
    cal_num = AD9226_FREQ_UB_LIGHT_CAL_NUM;
    cal_den = AD9226_FREQ_UB_LIGHT_CAL_DEN;
  }

  return AD9226_ApplyCalibrationRatioU64(frequency_milli_hz,
                                         cal_num,
                                         cal_den);
}

/* 基波幅值独立校准。 */
static uint32_t AD9226_ApplyFundamentalAmpCalibration(uint32_t value_mv)
{
  uint32_t cal_num;
  uint32_t cal_den;

  if (ad9226_frame_filter_mode == AD9226_FILTER_ANTI_J)
  {
    cal_num = AD9226_FUNDAMENTAL_ANTI_J_CAL_NUM;
    cal_den = AD9226_FUNDAMENTAL_ANTI_J_CAL_DEN;
  }
  else
  {
    if (ad9226_frame_signal_mode == AD9226_SIGNAL_UA)
    {
      cal_num = AD9226_FUNDAMENTAL_UA_LIGHT_CAL_NUM;
      cal_den = AD9226_FUNDAMENTAL_UA_LIGHT_CAL_DEN;
    }
    else
    {
      cal_num = AD9226_FUNDAMENTAL_UB_LIGHT_CAL_NUM;
      cal_den = AD9226_FUNDAMENTAL_UB_LIGHT_CAL_DEN;
    }
  }

  return AD9226_ApplyCalibrationRatioU32(value_mv, cal_num, cal_den);
}

/* “谐波1幅值”显示栏独立校准。 */
static uint32_t AD9226_ApplyHarmonic1AmpCalibration(uint32_t value_mv)
{
  uint32_t cal_num;
  uint32_t cal_den;
  uint32_t calibrated_mv;
  uint32_t freq_hz = ad9226_measurement.frequency_hz;
  uint32_t is_50k =
      ((freq_hz >= (AD9226_HARMONIC1_50K_CENTER_HZ -
                    AD9226_HARMONIC1_50K_TOLERANCE_HZ)) &&
       (freq_hz <= (AD9226_HARMONIC1_50K_CENTER_HZ +
                    AD9226_HARMONIC1_50K_TOLERANCE_HZ))) ? 1U : 0U;

  if (ad9226_frame_filter_mode == AD9226_FILTER_ANTI_J)
  {
    if (is_50k != 0U)
    {
      cal_num = AD9226_HARMONIC1_ANTI_J_50K_CAL_NUM;
      cal_den = AD9226_HARMONIC1_ANTI_J_50K_CAL_DEN;
    }
    else
    {
      cal_num = AD9226_HARMONIC1_ANTI_J_CAL_NUM;
      cal_den = AD9226_HARMONIC1_ANTI_J_CAL_DEN;
    }
  }
  else
  {
    if (ad9226_frame_signal_mode == AD9226_SIGNAL_UA)
    {
      if (is_50k != 0U)
      {
        cal_num = AD9226_HARMONIC1_UA_LIGHT_50K_CAL_NUM;
        cal_den = AD9226_HARMONIC1_UA_LIGHT_50K_CAL_DEN;
      }
      else
      {
        cal_num = AD9226_HARMONIC1_UA_LIGHT_CAL_NUM;
        cal_den = AD9226_HARMONIC1_UA_LIGHT_CAL_DEN;
      }
    }
    else
    {
      if (is_50k != 0U)
      {
        cal_num = AD9226_HARMONIC1_UB_LIGHT_50K_CAL_NUM;
        cal_den = AD9226_HARMONIC1_UB_LIGHT_50K_CAL_DEN;
      }
      else
      {
        cal_num = AD9226_HARMONIC1_UB_LIGHT_CAL_NUM;
        cal_den = AD9226_HARMONIC1_UB_LIGHT_CAL_DEN;
      }
    }
  }

  calibrated_mv = AD9226_ApplyCalibrationRatioU32(value_mv, cal_num, cal_den);
  if (ad9226_frame_filter_mode == AD9226_FILTER_ANTI_J)
  {
    calibrated_mv =
        AD9226_ApplyHarmonic1AntiJLinearCompensation(calibrated_mv);
  }
  else
  {
    calibrated_mv =
        AD9226_ApplyHarmonic1LightLinearCompensation(calibrated_mv);
  }

  return calibrated_mv;
}

/* 只补偿Ua/Ub LIGHT的谐波1显示值，修正大幅度时误差随Vpp增大的问题。 */
static uint32_t AD9226_ApplyHarmonic1LightLinearCompensation(
    uint32_t value_mv)
{
  uint64_t scaled =
      (uint64_t)value_mv * AD9226_HARMONIC1_LIGHT_LINEAR_NUM;

  if (scaled <= AD9226_HARMONIC1_LIGHT_LINEAR_OFFSET_MV)
  {
    return 0U;
  }

  scaled -= AD9226_HARMONIC1_LIGHT_LINEAR_OFFSET_MV;
  return (uint32_t)((scaled + (AD9226_HARMONIC1_LIGHT_LINEAR_DEN / 2U)) /
                    AD9226_HARMONIC1_LIGHT_LINEAR_DEN);
}

/* ANTI_J初始使用与Ub/LIGHT相同的谐波1线性补偿，后续可独立调节。 */
static uint32_t AD9226_ApplyHarmonic1AntiJLinearCompensation(
    uint32_t value_mv)
{
  uint64_t scaled =
      (uint64_t)value_mv * AD9226_HARMONIC1_ANTI_J_LINEAR_NUM;

  if (scaled <= AD9226_HARMONIC1_ANTI_J_LINEAR_OFFSET_MV)
  {
    return 0U;
  }

  scaled -= AD9226_HARMONIC1_ANTI_J_LINEAR_OFFSET_MV;
  return (uint32_t)((scaled + (AD9226_HARMONIC1_ANTI_J_LINEAR_DEN / 2U)) /
                    AD9226_HARMONIC1_ANTI_J_LINEAR_DEN);
}

/* “谐波2幅值”显示栏独立校准。 */
static uint32_t AD9226_ApplyHarmonic2AmpCalibration(uint32_t value_mv)
{
  uint32_t cal_num;
  uint32_t cal_den;

  if (ad9226_frame_filter_mode == AD9226_FILTER_ANTI_J)
  {
    cal_num = AD9226_HARMONIC2_ANTI_J_CAL_NUM;
    cal_den = AD9226_HARMONIC2_ANTI_J_CAL_DEN;
  }
  else
  {
    if (ad9226_frame_signal_mode == AD9226_SIGNAL_UA)
    {
      cal_num = AD9226_HARMONIC2_UA_LIGHT_CAL_NUM;
      cal_den = AD9226_HARMONIC2_UA_LIGHT_CAL_DEN;
    }
    else
    {
      cal_num = AD9226_HARMONIC2_UB_LIGHT_CAL_NUM;
      cal_den = AD9226_HARMONIC2_UB_LIGHT_CAL_DEN;
    }
  }

  return AD9226_ApplyCalibrationRatioU32(value_mv, cal_num, cal_den);
}

/* 从码值直方图两端各跳过少量样本，得到抗异常点的最小值和最大值。 */
static void AD9226_FindRobustRange(uint32_t *min_value, uint32_t *max_value)
{
  uint32_t accumulated = 0U;
  uint32_t robust_min = *min_value;
  uint32_t robust_max = *max_value;
  for (uint32_t code = 0U; code <= AD9226_ADC_MAX_CODE; code++)
  {
    accumulated += ad9226_sample_histogram[code];
    if (accumulated > AD9226_VPP_TRIM_SAMPLES)
    {
      robust_min = code;
      break;
    }
  }

  accumulated = 0U;
  for (uint32_t code = AD9226_ADC_MAX_CODE + 1U; code > 0U; code--)
  {
    uint32_t index = code - 1U;

    accumulated += ad9226_sample_histogram[index];
    if (accumulated > AD9226_VPP_TRIM_SAMPLES)
    {
      robust_max = index;
      break;
    }
  }

  if (robust_max > robust_min)
  {
    *min_value = robust_min;
    *max_value = robust_max;
  }
}

/* 在稳健极值附近使用相邻三点拟合抛物线，估算采样点之间的真实峰顶。
 * 返回值放大1000倍，避免峰顶插值结果在换算成mV前被整数截断。
 */
static uint32_t AD9226_InterpolateVppX1000(uint32_t min_value,
                                           uint32_t max_value)
{
  float interpolated_min = (float)min_value;
  float interpolated_max = (float)max_value;

  for (uint32_t i = 1U; (i + 1U) < AD9226_TOTAL_SAMPLES; i++)
  {
    float left = (float)AD9226_GetSample(i - 1U);
    float center = (float)AD9226_GetSample(i);
    float right = (float)AD9226_GetSample(i + 1U);
    float denominator = left - (2.0f * center) + right;

    if ((center >= left) && (center >= right) &&
        (center <= (float)max_value) && (denominator < -0.0001f))
    {
      float delta = 0.5f * (left - right) / denominator;

      if ((delta >= -0.5f) && (delta <= 0.5f))
      {
        float peak = center - (0.25f * (left - right) * delta);

        if (peak > interpolated_max)
        {
          interpolated_max = peak;
        }
      }
    }

    if ((center <= left) && (center <= right) &&
        (center >= (float)min_value) && (denominator > 0.0001f))
    {
      float delta = 0.5f * (left - right) / denominator;

      if ((delta >= -0.5f) && (delta <= 0.5f))
      {
        float peak = center - (0.25f * (left - right) * delta);

        if (peak < interpolated_min)
        {
          interpolated_min = peak;
        }
      }
    }
  }

  if (interpolated_max <= interpolated_min)
  {
    return (max_value - min_value) * 1000U;
  }

  return (uint32_t)(((interpolated_max - interpolated_min) * 1000.0f) + 0.5f);
}

static void AD9226_ClearMeasurement(void)
{
  ad9226_measurement.measure_valid = 0U;
  ad9226_measurement.cycle_count = 0U;
  ad9226_measurement.period_samples = 0U;
  ad9226_measurement.period_samples_x1000 = 0U;
  ad9226_measurement.frequency_hz = 0U;
  ad9226_measurement.frequency_milli_hz = 0U;
  ad9226_measurement.period_us = 0U;
  ad9226_measurement.period_ns = 0U;
}

/* 应用当前滤波模式。
 * NONE：只复制原始数据；
 * LIGHT：复制后去除孤立尖峰；
 * ANTI_J：在LIGHT基础上再做750kHz低通，抑制第三问1MHz及以上干扰。
 */
static void AD9226_ApplyFilter(void)
{
  AD9226_FilterMode mode = ad9226_filter_mode;

  ad9226_frame_signal_mode = ad9226_signal_mode;
  ad9226_frame_filter_mode = mode;

  AD9226_CopyRawToFiltered();

  if (mode != AD9226_FILTER_NONE)
  {
    AD9226_RemoveSpikes();
  }

  if (mode == AD9226_FILTER_ANTI_J)
  {
    AD9226_ApplyAntiJLowPass();
  }

  ad9226_filter_ready = 1U;
}

/* 每帧先把原始DMA数据复制到filtered_samples[]，后面所有处理统一读该数组。 */
static void AD9226_CopyRawToFiltered(void)
{
  for (uint32_t i = 0U; i < AD9226_TOTAL_SAMPLES; i++)
  {
    ad9226_filtered_samples[i] = (uint16_t)AD9226_GetRawSample(i);
  }
}

/* 去除孤立尖峰。
 * 如果左右两个点接近，而中间点突然跳变，就用左右均值替换中间点。
 */
static void AD9226_RemoveSpikes(void)
{
  for (uint32_t i = 1U; (i + 1U) < AD9226_TOTAL_SAMPLES; i++)
  {
    uint32_t left = ad9226_filtered_samples[i - 1U];
    uint32_t center = ad9226_filtered_samples[i];
    uint32_t right = ad9226_filtered_samples[i + 1U];
    uint32_t middle = (left + right + 1U) / 2U;
    uint32_t neighbor_diff = (left >= right) ? (left - right) : (right - left);
    uint32_t center_diff = (center >= middle) ?
                           (center - middle) : (middle - center);

    if ((neighbor_diff <= AD9226_SPIKE_FILTER_NEIGHBOR_DIFF) &&
        (center_diff >= AD9226_SPIKE_FILTER_THRESHOLD))
    {
      ad9226_filtered_samples[i] = (uint16_t)middle;
    }
  }
}

/* 第三问抗干扰滤波入口。
 * FIR为线性相位，基波及各次谐波获得相同延时，叠加后的波形形状不会被相移扭曲。
 * 环形历史缓存避免再开一组8192点临时数组；起始历史填首点，防止帧头产生大跳变。
 */
static void AD9226_ApplyAntiJLowPass(void)
{
  float history[AD9226_ANTI_J_FIR_TAPS];
  uint32_t write_index = 0U;

  for (uint32_t tap = 0U; tap < AD9226_ANTI_J_FIR_TAPS; tap++)
  {
    history[tap] = (float)ad9226_filtered_samples[0U];
  }

  for (uint32_t i = 0U; i < AD9226_TOTAL_SAMPLES; i++)
  {
    float output = 0.0f;
    uint32_t read_index;

    history[write_index] = (float)ad9226_filtered_samples[i];
    read_index = write_index;

    for (uint32_t tap = 0U; tap < AD9226_ANTI_J_FIR_TAPS; tap++)
    {
      output += ad9226_anti_j_fir[tap] * history[read_index];
      read_index = (read_index == 0U) ?
                   (AD9226_ANTI_J_FIR_TAPS - 1U) : (read_index - 1U);
    }

    if (output < 0.0f)
    {
      output = 0.0f;
    }
    else if (output > (float)AD9226_ADC_MAX_CODE)
    {
      output = (float)AD9226_ADC_MAX_CODE;
    }

    ad9226_filtered_samples[i] = (uint16_t)(output + 0.5f);
    write_index++;
    if (write_index >= AD9226_ANTI_J_FIR_TAPS)
    {
      write_index = 0U;
    }
  }
}

/* 查找一个上升沿触发点，用于后续波形显示时定位相位。 */
static uint32_t AD9226_FindRisingTrigger(uint32_t level, uint32_t hysteresis)
{
  uint32_t search_limit = AD9226_TOTAL_SAMPLES / 2U;
  uint32_t low_level = (level > hysteresis) ? (level - hysteresis) : 0U;
  uint32_t high_level = level + hysteresis;
  uint32_t armed;

  if (high_level > AD9226_ADC_MAX_CODE)
  {
    high_level = AD9226_ADC_MAX_CODE;
  }

  armed = (AD9226_GetSample(0U) <= low_level) ? 1U : 0U;
  for (uint32_t i = 1U; i < search_limit; i++)
  {
    uint32_t current = AD9226_GetSample(i);

    if ((armed != 0U) && (current >= high_level))
    {
      return i;
    }
    if (current <= low_level)
    {
      armed = 1U;
    }
    else if (current >= high_level)
    {
      armed = 0U;
    }
  }

  return AD9226_TRIGGER_NOT_FOUND;
}

/* 根据AMDF估计出的周期点数换算基频和周期。 */
static void AD9226_MeasurePeriodAndFrequency(uint32_t level,
                                              uint32_t hysteresis)
{
  uint32_t period_samples_x1000;
  uint64_t frequency_milli_hz;
  uint64_t period_ns;

  AD9226_ClearMeasurement();

  period_samples_x1000 = AD9226_EstimatePeriodAmdfX1000();
  if (period_samples_x1000 == 0U)
  {
    return;
  }
  period_samples_x1000 =
      AD9226_CorrectShortPeriodWithRisingEdge(period_samples_x1000,
                                             level,
                                             hysteresis);
  period_samples_x1000 =
      AD9226_CorrectHighFreqPeriodX1000(period_samples_x1000,
                                        level,
                                        hysteresis);

  frequency_milli_hz =
      (((uint64_t)AD9226_SAMPLE_RATE_HZ * 1000000ULL) +
       (period_samples_x1000 / 2U)) / period_samples_x1000;
  frequency_milli_hz =
      AD9226_ApplyFrequencyCalibrationMilliHz(frequency_milli_hz);
  period_ns =
      (((uint64_t)period_samples_x1000 * 1000000ULL) +
       (AD9226_SAMPLE_RATE_HZ / 2U)) / AD9226_SAMPLE_RATE_HZ;

  ad9226_measurement.cycle_count =
      (uint32_t)(((uint64_t)AD9226_TOTAL_SAMPLES * 1000ULL) /
                 period_samples_x1000);
  ad9226_measurement.period_samples_x1000 = period_samples_x1000;
  ad9226_measurement.period_samples = (period_samples_x1000 + 500U) / 1000U;
  ad9226_measurement.frequency_milli_hz = (uint32_t)frequency_milli_hz;
  ad9226_measurement.frequency_hz =
      (uint32_t)((frequency_milli_hz + 500ULL) / 1000ULL);
  ad9226_measurement.period_ns = (uint32_t)period_ns;
  ad9226_measurement.period_us = (uint32_t)((period_ns + 500ULL) / 1000ULL);
  ad9226_measurement.measure_valid = 1U;
}

/* AMDF周期估计。
 * 对每个候选周期lag，计算x[n]与x[n+lag]的平均差值；
 * 差值越小，说明该lag越接近真实周期。优先选择靠近全局最优的第一个局部最小值，
 * 这样能避免把真实周期的整数倍误认为基波周期。
 */
static uint32_t AD9226_EstimatePeriodAmdfX1000(void)
{
  uint32_t min_period = AD9226_GetMinPeriodSamples();
  uint32_t max_period = AD9226_PERIOD_MAX_SAMPLES;
  uint32_t sample_count = AD9226_PERIOD_SCORE_SAMPLES;
  uint32_t best_period = 0U;
  uint32_t selected_period = 0U;
  uint64_t best_score = 0xFFFFFFFFFFFFFFFFULL;
  uint64_t near_best_limit;
  uint64_t noise_margin;
  uint32_t result_x1000;

  if (max_period >= (AD9226_TOTAL_SAMPLES - 2U))
  {
    max_period = AD9226_TOTAL_SAMPLES - 2U;
  }

  if (sample_count > ((AD9226_TOTAL_SAMPLES - 1U) - max_period))
  {
    sample_count = (AD9226_TOTAL_SAMPLES - 1U) - max_period;
  }

  if ((min_period >= max_period) || (sample_count < 16U))
  {
    return 0U;
  }

  for (uint32_t period = min_period; period <= max_period; period++)
  {
    uint64_t score = AD9226_CalcAmdfScore(period, sample_count);

    ad9226_period_scores[period] = score;
    if (score < best_score)
    {
      best_score = score;
      best_period = period;
    }
  }

  noise_margin = (uint64_t)sample_count * 2ULL;
  near_best_limit =
      ((best_score * AD9226_PERIOD_NEAR_BEST_PERCENT) + 99ULL) / 100ULL;
  if ((near_best_limit - best_score) < noise_margin)
  {
    near_best_limit = best_score + noise_margin;
  }

  /* AMDF在真实周期及其整数倍都会偏小，因此选择靠前的局部最小值作为基波周期。 */
  for (uint32_t period = min_period; period <= max_period; period++)
  {
    uint64_t current = ad9226_period_scores[period];
    uint64_t left = (period > min_period) ?
                    ad9226_period_scores[period - 1U] : current;
    uint64_t right = (period < max_period) ?
                     ad9226_period_scores[period + 1U] : current;

    /* 搜索下限处没有左邻点。只有该点比右邻点明显更低时，才把它
     * 认作真实的最高基频周期；避免把低频平滑波形的小延时误判为周期。
     */
    if ((current <= near_best_limit) &&
        (((period == min_period) &&
          ((current * 100ULL) <=
           (right * AD9226_PERIOD_EDGE_MINIMUM_PERCENT))) ||
         ((period > min_period) &&
          (current <= left) &&
          (current <= right))))
    {
      selected_period = period;
      break;
    }
  }

  if (selected_period == 0U)
  {
    selected_period = best_period;
  }

  if ((selected_period > min_period) && (selected_period < max_period))
  {
    float left = (float)ad9226_period_scores[selected_period - 1U];
    float center = (float)ad9226_period_scores[selected_period];
    float right = (float)ad9226_period_scores[selected_period + 1U];
    float denom = left - (2.0f * center) + right;

    if (denom > 0.0f)
    {
      float delta = 0.5f * (left - right) / denom;

      if (delta > 0.5f)
      {
        delta = 0.5f;
      }
      else if (delta < -0.5f)
      {
        delta = -0.5f;
      }

      result_x1000 =
          (uint32_t)(((float)selected_period + delta) * 1000.0f + 0.5f);
      return AD9226_RefineFundamentalPeriodX1000(result_x1000);
    }
  }

  result_x1000 = selected_period * 1000U;
  return AD9226_RefineFundamentalPeriodX1000(result_x1000);
}

/* 把AMDF找到的“多个周期总长度”还原为一个基波周期。
 * 先从最短的合法候选周期开始，用小数延时线性插值比较x[n]和x[n+T]；
 * 只有整段波形（包含基波和所有谐波）都能重复时才接受，避免把某个谐波
 * 自己的周期误当成基波周期。
 */
static uint32_t AD9226_RefineFundamentalPeriodX1000(
    uint32_t period_samples_x1000)
{
  uint32_t min_period_x1000 = AD9226_GetMinPeriodSamples() * 1000U;
  uint32_t sample_count = AD9226_PERIOD_SCORE_SAMPLES;
  uint32_t max_divider;
  uint32_t vpp_sample = ad9226_measurement.vpp_sample;
  uint64_t error_limit;

  if (period_samples_x1000 < (min_period_x1000 * 2U))
  {
    return period_samples_x1000;
  }

  if (vpp_sample < AD9226_TRIGGER_MIN_VPP)
  {
    vpp_sample = AD9226_TRIGGER_MIN_VPP;
  }

  error_limit = ((uint64_t)sample_count * (uint64_t)vpp_sample *
                 AD9226_PERIOD_REPEAT_ERROR_PERCENT) / 100ULL;
  max_divider = period_samples_x1000 / min_period_x1000;
  if (max_divider > AD9226_PERIOD_MAX_DIVIDER)
  {
    max_divider = AD9226_PERIOD_MAX_DIVIDER;
  }

  /* 从最大除数开始，即优先选择最短且能让完整波形重复的周期。 */
  for (uint32_t divider = max_divider; divider >= 2U; divider--)
  {
    uint32_t candidate_x1000 =
        (period_samples_x1000 + (divider / 2U)) / divider;
    uint64_t score;

    if (candidate_x1000 < min_period_x1000)
    {
      continue;
    }

    score = AD9226_CalcFractionalAmdfScore(candidate_x1000, sample_count);
    if (score <= error_limit)
    {
      return candidate_x1000;
    }
  }

  return period_samples_x1000;
}

/* 高频段上升沿周期估计。
 * 290kHz~330kHz时一个周期只有12~14个采样点，AMDF有时会选到2倍周期；
 * 这里用上升沿过触发电平的位置做线性插值，得到更细的周期点数。
 */
static uint32_t AD9226_EstimateRisingPeriodX1000(uint32_t level,
                                                 uint32_t hysteresis)
{
  uint32_t low_level = (level > hysteresis) ? (level - hysteresis) : 0U;
  uint32_t high_level = level + hysteresis;
  uint32_t previous_sample = AD9226_GetSample(0U);
  uint32_t previous_cross_q16 = 0U;
  uint32_t have_previous_cross = 0U;
  uint32_t armed = (previous_sample <= low_level) ? 1U : 0U;
  uint32_t period_count = 0U;
  uint64_t period_sum_q16 = 0ULL;

  if (high_level > AD9226_ADC_MAX_CODE)
  {
    high_level = AD9226_ADC_MAX_CODE;
  }

  for (uint32_t i = 1U; i < AD9226_TOTAL_SAMPLES; i++)
  {
    uint32_t current_sample = AD9226_GetSample(i);

    if ((armed != 0U) && (current_sample >= high_level))
    {
      uint32_t cross_q16 = i << 16;

      if (current_sample > previous_sample)
      {
        uint32_t span = current_sample - previous_sample;
        uint32_t rise = (level > previous_sample) ?
                        (level - previous_sample) : 0U;

        if (rise > span)
        {
          rise = span;
        }

        cross_q16 = ((i - 1U) << 16) +
                    (uint32_t)(((uint64_t)rise << 16) / span);
      }

      if (have_previous_cross != 0U)
      {
        period_sum_q16 += cross_q16 - previous_cross_q16;
        period_count++;
      }

      previous_cross_q16 = cross_q16;
      have_previous_cross = 1U;
      armed = 0U;
    }

    if (current_sample <= low_level)
    {
      armed = 1U;
    }

    previous_sample = current_sample;
  }

  if (period_count < AD9226_ZERO_CROSS_MIN_PERIODS)
  {
    return 0U;
  }

  return (uint32_t)((((period_sum_q16 * 1000ULL) / period_count) +
                     32768ULL) >> 16);
}

/* AMDF偶发会把平滑低频正弦的小延时误当成周期。
 * 上升沿测得的周期如果明显更长，并且整段重复性更好，就用上升沿周期纠正。
 */
static uint32_t AD9226_CorrectShortPeriodWithRisingEdge(
    uint32_t period_samples_x1000,
    uint32_t level,
    uint32_t hysteresis)
{
  uint32_t rising_period_x1000;
  uint32_t max_period_x1000;
  uint32_t max_lag_samples;
  uint32_t sample_count = AD9226_PERIOD_SCORE_SAMPLES;
  uint64_t rising_freq_hz;
  uint64_t amdf_score;
  uint64_t rising_score;

  if (period_samples_x1000 == 0U)
  {
    return 0U;
  }

  rising_period_x1000 = AD9226_EstimateRisingPeriodX1000(level, hysteresis);
  if (rising_period_x1000 == 0U)
  {
    return period_samples_x1000;
  }

  rising_freq_hz =
      (((uint64_t)AD9226_SAMPLE_RATE_HZ * 1000ULL) +
       (rising_period_x1000 / 2U)) / rising_period_x1000;

  if ((rising_freq_hz < AD9226_BASE_MIN_FREQ_HZ) ||
      (rising_freq_hz > AD9226_GetBaseMaxFreqHz()))
  {
    return period_samples_x1000;
  }

  if (((uint64_t)rising_period_x1000 * 100ULL) <
      ((uint64_t)period_samples_x1000 *
       AD9226_PERIOD_RISING_LONGER_PERCENT))
  {
    return period_samples_x1000;
  }

  max_period_x1000 = (rising_period_x1000 > period_samples_x1000) ?
                     rising_period_x1000 :
                     period_samples_x1000;
  max_lag_samples = (max_period_x1000 + 999U) / 1000U;

  if ((max_lag_samples + 1U) >= AD9226_TOTAL_SAMPLES)
  {
    return period_samples_x1000;
  }

  if (sample_count > ((AD9226_TOTAL_SAMPLES - 1U) - max_lag_samples))
  {
    sample_count = (AD9226_TOTAL_SAMPLES - 1U) - max_lag_samples;
  }

  if (sample_count < 16U)
  {
    return period_samples_x1000;
  }

  amdf_score = AD9226_CalcFractionalAmdfScore(period_samples_x1000,
                                             sample_count);
  rising_score = AD9226_CalcFractionalAmdfScore(rising_period_x1000,
                                               sample_count);

  if ((rising_score * 100ULL) <=
      (amdf_score * AD9226_PERIOD_RISING_SCORE_PERCENT))
  {
    return rising_period_x1000;
  }

  return period_samples_x1000;
}

/* 高频段周期纠正。
 * 如果AMDF把300kHz附近的信号误判为150kHz左右，说明选到了2倍周期；
 * 上升沿插值周期若落在240kHz~380kHz，并且与AMDF周期或其1/2、1/3接近，
 * 就采用上升沿周期作为最终基波周期。
 */
static uint32_t AD9226_CorrectHighFreqPeriodX1000(uint32_t period_samples_x1000,
                                                  uint32_t level,
                                                  uint32_t hysteresis)
{
  uint32_t rising_period_x1000;
  uint32_t base_max_freq_hz = AD9226_GetBaseMaxFreqHz();
  uint64_t rising_freq_hz;

  if (period_samples_x1000 == 0U)
  {
    return 0U;
  }

  rising_period_x1000 = AD9226_EstimateRisingPeriodX1000(level, hysteresis);
  if (rising_period_x1000 == 0U)
  {
    return period_samples_x1000;
  }

  rising_freq_hz =
      (((uint64_t)AD9226_SAMPLE_RATE_HZ * 1000ULL) +
       (rising_period_x1000 / 2U)) / rising_period_x1000;

  if ((base_max_freq_hz < AD9226_HIGH_FREQ_CORRECT_MIN_HZ) ||
      (rising_freq_hz < AD9226_HIGH_FREQ_CORRECT_MIN_HZ) ||
      (rising_freq_hz > base_max_freq_hz))
  {
    return period_samples_x1000;
  }

  if (AD9226_IsPeriodClose(period_samples_x1000,
                           rising_period_x1000,
                           AD9226_HIGH_FREQ_MATCH_PERCENT) != 0U)
  {
    return rising_period_x1000;
  }

  for (uint32_t divider = 2U; divider <= 3U; divider++)
  {
    uint32_t candidate_x1000 =
        (period_samples_x1000 + (divider / 2U)) / divider;

    if (AD9226_IsPeriodClose(candidate_x1000,
                             rising_period_x1000,
                             AD9226_HIGH_FREQ_MATCH_PERCENT) != 0U)
    {
      return rising_period_x1000;
    }
  }

  return period_samples_x1000;
}

static uint32_t AD9226_IsPeriodClose(uint32_t a_x1000,
                                     uint32_t b_x1000,
                                     uint32_t percent)
{
  uint32_t diff;
  uint32_t reference;

  if ((a_x1000 == 0U) || (b_x1000 == 0U))
  {
    return 0U;
  }

  diff = (a_x1000 >= b_x1000) ? (a_x1000 - b_x1000) :
                                (b_x1000 - a_x1000);
  reference = (a_x1000 > b_x1000) ? a_x1000 : b_x1000;

  return (((uint64_t)diff * 100ULL) <=
          ((uint64_t)reference * percent)) ? 1U : 0U;
}

/* 计算某个候选周期lag的AMDF分数。分数越小，两个延迟波形越相似。 */
static uint64_t AD9226_CalcAmdfScore(uint32_t lag, uint32_t sample_count)
{
  uint64_t score = 0ULL;

  for (uint32_t i = 0U; i < sample_count; i++)
  {
    uint32_t a = AD9226_GetSample(i);
    uint32_t b = AD9226_GetSample(i + lag);

    score += (a >= b) ? (a - b) : (b - a);
  }

  return score;
}

/* 计算带小数采样点延时的AMDF分数。
 * 例如70kHz在4MHz采样下周期为57.143点，不能只比较整数57点；
 * 对延时位置做线性插值后，可以正确识别这种非整数周期。
 */
static uint64_t AD9226_CalcFractionalAmdfScore(
    uint32_t lag_samples_x1000,
    uint32_t sample_count)
{
  uint64_t lag_q16 =
      (((uint64_t)lag_samples_x1000 << 16) + 500ULL) / 1000ULL;
  uint32_t lag_integer = (uint32_t)(lag_q16 >> 16);
  uint32_t lag_fraction = (uint32_t)(lag_q16 & 0xFFFFULL);
  uint32_t max_count;
  uint64_t score = 0ULL;

  if ((lag_integer + 1U) >= AD9226_TOTAL_SAMPLES)
  {
    return 0xFFFFFFFFFFFFFFFFULL;
  }

  max_count = AD9226_TOTAL_SAMPLES - lag_integer - 1U;
  if (sample_count > max_count)
  {
    sample_count = max_count;
  }

  for (uint32_t i = 0U; i < sample_count; i++)
  {
    uint32_t delayed0 = AD9226_GetSample(i + lag_integer);
    uint32_t delayed1 = AD9226_GetSample(i + lag_integer + 1U);
    int32_t delayed =
        (int32_t)delayed0 +
        (int32_t)(((int64_t)((int32_t)delayed1 - (int32_t)delayed0) *
                   (int64_t)lag_fraction) >> 16);
    int32_t diff = (int32_t)AD9226_GetSample(i) - delayed;

    score += (uint64_t)((diff >= 0) ? diff : -diff);
  }

  return score;
}

/* 谐波分析。
 * 先算基波幅值，再从2阶开始扫描候选谐波，保留幅值最大的两个有效谐波。
 */
void AD9226_AnalyzeHarmonics(void)
{
  uint32_t start_index = ad9226_measurement.trigger_index;
  uint32_t period_samples = ad9226_measurement.period_samples;
  uint32_t best1_order = 0U;
  uint32_t best2_order = 0U;
  uint32_t best1_amp = 0U;
  uint32_t best2_amp = 0U;
  uint32_t fundamental_raw_amp = 0U;
  uint32_t harmonic1_raw_amp = 0U;
  uint32_t harmonic2_raw_amp = 0U;
  uint32_t max_freq_hz = AD9226_GetComponentMaxFreqHz();

  ad9226_measurement.fundamental_amp_mv = 0U;
  ad9226_measurement.harmonic1_order = 0U;
  ad9226_measurement.harmonic1_freq_hz = 0U;
  ad9226_measurement.harmonic1_amp_mv = 0U;
  ad9226_measurement.harmonic2_order = 0U;
  ad9226_measurement.harmonic2_freq_hz = 0U;
  ad9226_measurement.harmonic2_amp_mv = 0U;

  if ((ad9226_measurement.measure_valid == 0U) || (period_samples < 4U))
  {
    return;
  }

  if ((start_index + period_samples) >= AD9226_TOTAL_SAMPLES)
  {
    start_index = 0U;
  }

  for (uint32_t order = 2U; order <= AD9226_HARMONIC_MAX_ORDER; order++)
  {
    uint32_t freq_hz = ad9226_measurement.frequency_hz * order;
    uint32_t amp_mv;

    if (freq_hz > (max_freq_hz + AD9226_COMPONENT_FREQ_TOLERANCE_HZ))
    {
      break;
    }

    amp_mv = AD9226_CalcHarmonicAmpMv(
        order,
        start_index,
        period_samples,
        ad9226_measurement.period_samples_x1000);
    if (amp_mv < AD9226_HARMONIC_MIN_MV)
    {
      continue;
    }

    if (amp_mv > best1_amp)
    {
      best2_amp = best1_amp;
      best2_order = best1_order;
      best1_amp = amp_mv;
      best1_order = order;
    }
    else if (amp_mv > best2_amp)
    {
      best2_amp = amp_mv;
      best2_order = order;
    }
  }

  if (best1_order != 0U)
  {
    if ((best2_order != 0U) && (best2_order < best1_order))
    {
      uint32_t tmp_order = best1_order;
      uint32_t tmp_amp = best1_amp;

      best1_order = best2_order;
      best1_amp = best2_amp;
      best2_order = tmp_order;
      best2_amp = tmp_amp;
    }

    harmonic1_raw_amp = best1_amp;
    harmonic2_raw_amp = best2_amp;
  }

  if (AD9226_CalcHarmonicSetAmpMv(
          start_index,
          period_samples,
          ad9226_measurement.period_samples_x1000,
          best1_order,
          best2_order,
          &fundamental_raw_amp,
          &harmonic1_raw_amp,
          &harmonic2_raw_amp) == 0U)
  {
    fundamental_raw_amp = AD9226_CalcHarmonicAmpMv(
        1U,
        start_index,
        period_samples,
        ad9226_measurement.period_samples_x1000);
    harmonic1_raw_amp = best1_amp;
    harmonic2_raw_amp = best2_amp;
  }

  ad9226_measurement.fundamental_amp_mv =
      AD9226_ApplyFundamentalAmpCalibration(fundamental_raw_amp);

  if (best1_order != 0U)
  {
    ad9226_measurement.harmonic1_order = best1_order;
    ad9226_measurement.harmonic1_freq_hz =
        ad9226_measurement.frequency_hz * best1_order;
    ad9226_measurement.harmonic1_amp_mv =
        AD9226_ApplyHarmonic1AmpCalibration(harmonic1_raw_amp);
  }

  if (best2_order != 0U)
  {
    ad9226_measurement.harmonic2_order = best2_order;
    ad9226_measurement.harmonic2_freq_hz =
        ad9226_measurement.frequency_hz * best2_order;
    ad9226_measurement.harmonic2_amp_mv =
        AD9226_ApplyHarmonic2AmpCalibration(harmonic2_raw_amp);
  }

  AD9226_UpdateRmsFromComponentAmps();
  AD9226_ApplyLightCompositeAmpCompensation();
  AD9226_ApplyLightHarmonicOutputCalibration();
  AD9226_ApplyAntiJCompositeAmpCompensation();

}

/* Ua/Ub LIGHT频谱显示补偿。
 * 纯正弦、双分量、三分量分开处理，且Ua与Ub使用完全独立的标定点。
 * 本函数在RMS计算后执行，不会改变Upp、Urms和基频。
 */
static void AD9226_ApplyLightCompositeAmpCompensation(void)
{
  static const uint32_t ua_pure_freq_hz[] =
      {10000U, 50000U, 100000U};
  static const uint16_t ua_pure_fund_scale[] =
      {1087U, 1103U, 1000U};
  static const uint32_t ua_three_freq_hz[] =
      {10000U, 50000U};
  static const uint16_t ua_three_fund_scale[] =
      {1613U, 1442U};
  static const uint16_t ua_three_h1_scale[] =
      {1667U, 1515U};
  static const uint16_t ua_three_h2_scale[] =
      {1667U, 1429U};
  uint32_t frequency_hz = ad9226_measurement.frequency_hz;
  uint32_t has_h1 =
      ((ad9226_measurement.harmonic1_order != 0U) &&
       (ad9226_measurement.harmonic1_amp_mv != 0U)) ? 1U : 0U;
  uint32_t has_h2 =
      ((ad9226_measurement.harmonic2_order != 0U) &&
       (ad9226_measurement.harmonic2_amp_mv != 0U)) ? 1U : 0U;
  uint32_t fund_scale = 1000U;
  uint32_t h1_scale = 1000U;
  uint32_t h2_scale = 1000U;

  if (ad9226_frame_filter_mode != AD9226_FILTER_LIGHT)
  {
    return;
  }

  if (ad9226_frame_signal_mode != AD9226_SIGNAL_UA)
  {
    /* 随机频点验证表明Ub原始正交投影已经准确，不做复合波经验补偿。 */
    return;
  }

  if (ad9226_frame_signal_mode == AD9226_SIGNAL_UA)
  {
    if (has_h1 == 0U)
    {
      fund_scale = AD9226_InterpolateScalePermille(
          frequency_hz, ua_pure_freq_hz, ua_pure_fund_scale, 3U);
    }
    else if (has_h2 != 0U)
    {
      fund_scale = AD9226_InterpolateScalePermille(
          frequency_hz, ua_three_freq_hz, ua_three_fund_scale, 2U);
      h1_scale = AD9226_InterpolateScalePermille(
          frequency_hz, ua_three_freq_hz, ua_three_h1_scale, 2U);
      h2_scale = AD9226_InterpolateScalePermille(
          frequency_hz, ua_three_freq_hz, ua_three_h2_scale, 2U);
    }
    else
    {
      /* 当前Ua双分量标定点为100kHz：64/32mV对应80/40mV。 */
      fund_scale = 1250U;
      h1_scale = 1250U;
    }
  }
  ad9226_measurement.fundamental_amp_mv =
      AD9226_ApplyCalibrationRatioU32(
          ad9226_measurement.fundamental_amp_mv, fund_scale, 1000U);

  if (has_h1 != 0U)
  {
    ad9226_measurement.harmonic1_amp_mv =
        AD9226_ApplyCalibrationRatioU32(
            ad9226_measurement.harmonic1_amp_mv, h1_scale, 1000U);
  }
  if (has_h2 != 0U)
  {
    ad9226_measurement.harmonic2_amp_mv =
        AD9226_ApplyCalibrationRatioU32(
            ad9226_measurement.harmonic2_amp_mv, h2_scale, 1000U);
  }
}

/* Ua/Ub共用的谐波最终显示校准。
 * 放在RMS计算之后，只改变谐波1、谐波2的屏幕幅值。
 */
static void AD9226_ApplyLightHarmonicOutputCalibration(void)
{
  if (ad9226_frame_filter_mode != AD9226_FILTER_LIGHT)
  {
    return;
  }

  ad9226_measurement.harmonic1_amp_mv =
      AD9226_ApplyCalibrationRatioU32(
          ad9226_measurement.harmonic1_amp_mv,
          AD9226_HARMONIC1_LIGHT_OUTPUT_CAL_NUM,
          AD9226_HARMONIC1_LIGHT_OUTPUT_CAL_DEN);
  ad9226_measurement.harmonic2_amp_mv =
      AD9226_ApplyCalibrationRatioU32(
          ad9226_measurement.harmonic2_amp_mv,
          AD9226_HARMONIC2_LIGHT_OUTPUT_CAL_NUM,
          AD9226_HARMONIC2_LIGHT_OUTPUT_CAL_DEN);
}

/* 第三问复合波频谱显示补偿。
 * 双分量和三分量分别使用实测标定点，并在相邻基频之间线性插值。
 * 本函数在RMS计算之后执行，因此只改变三个频谱幅值显示值。
 */
static void AD9226_ApplyAntiJCompositeAmpCompensation(void)
{
  static const uint32_t two_tone_freq_hz[] =
      {10000U, 50000U, 100000U, 150000U, 200000U, 250000U};
  static const uint16_t two_tone_fund_scale[] =
      {1190U, 1351U, 1087U, 1231U, 1143U, 1127U};
  static const uint16_t two_tone_h1_scale[] =
      {1389U, 1290U, 1250U, 1333U, 1250U, 1379U};
  static const uint32_t three_tone_freq_hz[] =
      {10000U, 50000U, 100000U, 150000U};
  static const uint16_t three_tone_fund_scale[] =
      {1515U, 1339U, 1500U, 1212U};
  static const uint16_t three_tone_h1_scale[] =
      {1667U, 1316U, 1515U, 1290U};
  static const uint16_t three_tone_h2_scale[] =
      {1667U, 1481U, 1429U, 1364U};
  uint32_t frequency_hz = ad9226_measurement.frequency_hz;
  uint32_t fund_scale;
  uint32_t h1_scale;

  if ((ad9226_frame_filter_mode != AD9226_FILTER_ANTI_J) ||
      (ad9226_measurement.harmonic1_order == 0U) ||
      (ad9226_measurement.harmonic1_amp_mv == 0U))
  {
    return;
  }

  if ((ad9226_measurement.harmonic2_order != 0U) &&
      (ad9226_measurement.harmonic2_amp_mv != 0U))
  {
    uint32_t h2_scale;

    fund_scale = AD9226_InterpolateScalePermille(
        frequency_hz, three_tone_freq_hz, three_tone_fund_scale, 4U);
    h1_scale = AD9226_InterpolateScalePermille(
        frequency_hz, three_tone_freq_hz, three_tone_h1_scale, 4U);
    h2_scale = AD9226_InterpolateScalePermille(
        frequency_hz, three_tone_freq_hz, three_tone_h2_scale, 4U);
    ad9226_measurement.harmonic2_amp_mv =
        AD9226_ApplyCalibrationRatioU32(
            ad9226_measurement.harmonic2_amp_mv, h2_scale, 1000U);
  }
  else
  {
    fund_scale = AD9226_InterpolateScalePermille(
        frequency_hz, two_tone_freq_hz, two_tone_fund_scale, 6U);
    h1_scale = AD9226_InterpolateScalePermille(
        frequency_hz, two_tone_freq_hz, two_tone_h1_scale, 6U);
  }

  ad9226_measurement.fundamental_amp_mv =
      AD9226_ApplyCalibrationRatioU32(
          ad9226_measurement.fundamental_amp_mv, fund_scale, 1000U);
  ad9226_measurement.harmonic1_amp_mv =
      AD9226_ApplyCalibrationRatioU32(
          ad9226_measurement.harmonic1_amp_mv, h1_scale, 1000U);
}

/* 对千分比标定点做分段线性插值，区间外保持端点比例。 */
static uint32_t AD9226_InterpolateScalePermille(
    uint32_t frequency_hz,
    const uint32_t *frequency_points,
    const uint16_t *scale_points,
    uint32_t point_count)
{
  if ((frequency_points == NULL) || (scale_points == NULL) ||
      (point_count == 0U))
  {
    return 1000U;
  }

  if (frequency_hz <= frequency_points[0])
  {
    return scale_points[0];
  }

  for (uint32_t i = 1U; i < point_count; i++)
  {
    if (frequency_hz <= frequency_points[i])
    {
      uint32_t x0 = frequency_points[i - 1U];
      uint32_t x1 = frequency_points[i];
      int32_t y0 = (int32_t)scale_points[i - 1U];
      int32_t y1 = (int32_t)scale_points[i];
      int64_t interpolated =
          ((int64_t)(y1 - y0) * (int64_t)(frequency_hz - x0));

      interpolated = (int64_t)y0 +
                     (interpolated / (int64_t)(x1 - x0));
      return (uint32_t)interpolated;
    }
  }

  return scale_points[point_count - 1U];
}

/* 用已经校准后的基波/谐波峰值幅值重新计算有效值。
 * 正弦分量频率不同且互相正交时：Urms = sqrt(U1^2 + Uh1^2 + Uh2^2) / sqrt(2)。
 */
static void AD9226_UpdateRmsFromComponentAmps(void)
{
  uint64_t sum_square_mv =
      ((uint64_t)ad9226_measurement.fundamental_amp_mv *
       (uint64_t)ad9226_measurement.fundamental_amp_mv) +
      ((uint64_t)ad9226_measurement.harmonic1_amp_mv *
       (uint64_t)ad9226_measurement.harmonic1_amp_mv) +
      ((uint64_t)ad9226_measurement.harmonic2_amp_mv *
       (uint64_t)ad9226_measurement.harmonic2_amp_mv);
  uint32_t rms_x10_mv;
  uint32_t rms_mv;

  rms_x10_mv = AD9226_IntegerSqrt64((sum_square_mv * 100ULL) / 2ULL);
  rms_mv = (rms_x10_mv + 5U) / 10U;

  /* 合成有效值按模式独立标定；峰峰值和各频谱幅值不经过这个比例。 */
  if (ad9226_frame_filter_mode == AD9226_FILTER_ANTI_J)
  {
    rms_mv = AD9226_ApplyCalibrationRatioU32(
        rms_mv,
        AD9226_RMS_ANTI_J_CAL_NUM,
        AD9226_RMS_ANTI_J_CAL_DEN);
  }
  else if ((ad9226_frame_filter_mode == AD9226_FILTER_LIGHT) &&
      (ad9226_frame_signal_mode == AD9226_SIGNAL_UA))
  {
    rms_mv = AD9226_ApplyCalibrationRatioU32(
        rms_mv,
        AD9226_RMS_UA_LIGHT_CAL_NUM,
        AD9226_RMS_UA_LIGHT_CAL_DEN);
  }
  else if ((ad9226_frame_filter_mode == AD9226_FILTER_LIGHT) &&
           (ad9226_frame_signal_mode == AD9226_SIGNAL_UB))
  {
    rms_mv = AD9226_ApplyCalibrationRatioU32(
        rms_mv,
        AD9226_RMS_UB_LIGHT_CAL_NUM,
        AD9226_RMS_UB_LIGHT_CAL_DEN);
  }

  ad9226_measurement.vrms_mv = rms_mv;
}

/* 计算指定order阶频率分量的正弦峰值。
 * 信号源设置250mVpp时，这里显示的分量幅值应为125mV；
 * 信号源设置100mVpp时，这里显示的分量幅值应为50mV。
 */
static uint32_t AD9226_CalcHarmonicAmpMv(uint32_t order,
                                         uint32_t start_index,
                                         uint32_t period_samples,
                                         uint32_t period_samples_x1000)
{
  float sum_y = 0.0f;
  float sum_cos = 0.0f;
  float sum_sin = 0.0f;
  float sum_cc = 0.0f;
  float sum_ss = 0.0f;
  float sum_cs = 0.0f;
  float sum_yc = 0.0f;
  float sum_ys = 0.0f;
  float centered_cc;
  float centered_ss;
  float centered_cs;
  float centered_yc;
  float centered_ys;
  float determinant;
  float cos_coeff;
  float sin_coeff;
  float amplitude_code;
  uint32_t cycle_count = 1U;
  uint32_t sample_count;
  uint32_t amp_mv;

  if ((period_samples == 0U) || (start_index >= AD9226_TOTAL_SAMPLES))
  {
    return 0U;
  }

  /* 不能使用四舍五入后的整数周期计算相位，否则70kHz等非整数周期
   * 会在连续投影时逐点累积相位误差。 */
  if (period_samples_x1000 == 0U)
  {
    period_samples_x1000 = period_samples * 1000U;
  }

  while ((cycle_count < AD9226_HARMONIC_ANALYSIS_MAX_CYCLES) &&
         ((start_index + ((cycle_count + 1U) * period_samples)) <
          AD9226_TOTAL_SAMPLES))
  {
    cycle_count++;
  }

  sample_count = period_samples * cycle_count;

  for (uint32_t n = 0U; n < sample_count; n++)
  {
    float sample = (float)AD9226_GetSample(start_index + n);
    float angle = (2.0f * AD9226_PI * (float)order * (float)n * 1000.0f) /
                  (float)period_samples_x1000;
    float cos_value = cosf(angle);
    float sin_value = sinf(angle);

    sum_y += sample;
    sum_cos += cos_value;
    sum_sin += sin_value;
    sum_cc += cos_value * cos_value;
    sum_ss += sin_value * sin_value;
    sum_cs += cos_value * sin_value;
    sum_yc += sample * cos_value;
    sum_ys += sample * sin_value;
  }

  /* 带直流项的最小二乘投影：y = A*cos(wt) + B*sin(wt) + C。
   * 比简单2/N投影更适合非整数周期，幅值不会明显跟着频率漂。
   */
  centered_cc = sum_cc - ((sum_cos * sum_cos) / (float)sample_count);
  centered_ss = sum_ss - ((sum_sin * sum_sin) / (float)sample_count);
  centered_cs = sum_cs - ((sum_cos * sum_sin) / (float)sample_count);
  centered_yc = sum_yc - ((sum_y * sum_cos) / (float)sample_count);
  centered_ys = sum_ys - ((sum_y * sum_sin) / (float)sample_count);
  determinant = (centered_cc * centered_ss) - (centered_cs * centered_cs);
  if (fabsf(determinant) < 0.000001f)
  {
    return 0U;
  }

  cos_coeff = ((centered_yc * centered_ss) -
               (centered_ys * centered_cs)) / determinant;
  sin_coeff = ((centered_ys * centered_cc) -
               (centered_yc * centered_cs)) / determinant;
  amplitude_code = sqrtf((cos_coeff * cos_coeff) +
                         (sin_coeff * sin_coeff));
  amp_mv = AD9226_ConvertAmplitudeCodeToMv(amplitude_code);
  /* 此处只返回未标定的投影幅值。基波、谐波1、谐波2在归类后分别标定。 */
  return amp_mv;
}

/* 联合拟合基波和两个已识别谐波的幅值，减少复合波中各分量互相泄漏。 */
static uint32_t AD9226_CalcHarmonicSetAmpMv(
    uint32_t start_index,
    uint32_t period_samples,
    uint32_t period_samples_x1000,
    uint32_t harmonic1_order,
    uint32_t harmonic2_order,
    uint32_t *fundamental_amp_mv,
    uint32_t *harmonic1_amp_mv,
    uint32_t *harmonic2_amp_mv)
{
  uint32_t orders[AD9226_HARMONIC_FIT_MAX_COMPONENTS];
  uint32_t component_count = 1U;
  uint32_t coeff_count;
  uint32_t cycle_count = 1U;
  uint32_t sample_count;
  float matrix[AD9226_HARMONIC_FIT_MAX_COEFFS]
              [AD9226_HARMONIC_FIT_MAX_COEFFS + 1U];
  float basis[AD9226_HARMONIC_FIT_MAX_COEFFS];

  if ((fundamental_amp_mv == NULL) ||
      (harmonic1_amp_mv == NULL) ||
      (harmonic2_amp_mv == NULL) ||
      (period_samples == 0U) ||
      (start_index >= AD9226_TOTAL_SAMPLES))
  {
    return 0U;
  }

  if (period_samples_x1000 == 0U)
  {
    period_samples_x1000 = period_samples * 1000U;
  }

  orders[0] = 1U;
  if (harmonic1_order != 0U)
  {
    orders[component_count++] = harmonic1_order;
  }
  if ((harmonic2_order != 0U) && (harmonic2_order != harmonic1_order))
  {
    orders[component_count++] = harmonic2_order;
  }

  while ((cycle_count < AD9226_HARMONIC_ANALYSIS_MAX_CYCLES) &&
         ((start_index + ((cycle_count + 1U) * period_samples)) <
          AD9226_TOTAL_SAMPLES))
  {
    cycle_count++;
  }

  sample_count = period_samples * cycle_count;
  coeff_count = 1U + (component_count * 2U);
  if ((sample_count < coeff_count) ||
      (coeff_count > AD9226_HARMONIC_FIT_MAX_COEFFS))
  {
    return 0U;
  }

  for (uint32_t row = 0U; row < AD9226_HARMONIC_FIT_MAX_COEFFS; row++)
  {
    for (uint32_t col = 0U; col <= AD9226_HARMONIC_FIT_MAX_COEFFS; col++)
    {
      matrix[row][col] = 0.0f;
    }
  }

  for (uint32_t n = 0U; n < sample_count; n++)
  {
    float sample = (float)AD9226_GetSample(start_index + n);

    basis[0] = 1.0f;
    for (uint32_t component = 0U; component < component_count; component++)
    {
      float angle = (2.0f * AD9226_PI * (float)orders[component] *
                     (float)n * 1000.0f) /
                    (float)period_samples_x1000;

      basis[1U + (component * 2U)] = cosf(angle);
      basis[2U + (component * 2U)] = sinf(angle);
    }

    for (uint32_t row = 0U; row < coeff_count; row++)
    {
      for (uint32_t col = 0U; col < coeff_count; col++)
      {
        matrix[row][col] += basis[row] * basis[col];
      }
      matrix[row][coeff_count] += basis[row] * sample;
    }
  }

  for (uint32_t col = 0U; col < coeff_count; col++)
  {
    uint32_t pivot_row = col;
    float pivot_abs = fabsf(matrix[col][col]);

    for (uint32_t row = col + 1U; row < coeff_count; row++)
    {
      float value_abs = fabsf(matrix[row][col]);

      if (value_abs > pivot_abs)
      {
        pivot_abs = value_abs;
        pivot_row = row;
      }
    }

    if (pivot_abs < 0.000001f)
    {
      return 0U;
    }

    if (pivot_row != col)
    {
      for (uint32_t k = 0U; k <= coeff_count; k++)
      {
        float tmp = matrix[col][k];

        matrix[col][k] = matrix[pivot_row][k];
        matrix[pivot_row][k] = tmp;
      }
    }

    {
      float pivot = matrix[col][col];

      for (uint32_t k = col; k <= coeff_count; k++)
      {
        matrix[col][k] /= pivot;
      }
    }

    for (uint32_t row = 0U; row < coeff_count; row++)
    {
      float factor;

      if (row == col)
      {
        continue;
      }

      factor = matrix[row][col];
      if (fabsf(factor) < 0.000001f)
      {
        continue;
      }

      for (uint32_t k = col; k <= coeff_count; k++)
      {
        matrix[row][k] -= factor * matrix[col][k];
      }
    }
  }

  *fundamental_amp_mv = AD9226_ConvertAmplitudeCodeToMv(
      sqrtf((matrix[1U][coeff_count] * matrix[1U][coeff_count]) +
            (matrix[2U][coeff_count] * matrix[2U][coeff_count])));
  *harmonic1_amp_mv = 0U;
  *harmonic2_amp_mv = 0U;

  if (harmonic1_order != 0U)
  {
    *harmonic1_amp_mv = AD9226_ConvertAmplitudeCodeToMv(
        sqrtf((matrix[3U][coeff_count] * matrix[3U][coeff_count]) +
              (matrix[4U][coeff_count] * matrix[4U][coeff_count])));
  }
  if ((harmonic2_order != 0U) && (component_count >= 3U))
  {
    *harmonic2_amp_mv = AD9226_ConvertAmplitudeCodeToMv(
        sqrtf((matrix[5U][coeff_count] * matrix[5U][coeff_count]) +
              (matrix[6U][coeff_count] * matrix[6U][coeff_count])));
  }

  return 1U;
}

static uint32_t AD9226_ConvertAmplitudeCodeToMv(float amplitude_code)
{
  uint32_t amp_mv;
  uint32_t frontend_gain;

  if (amplitude_code <= 0.0f)
  {
    return 0U;
  }

  amp_mv = (uint32_t)((((uint64_t)(amplitude_code * 1000.0f) *
                        AD9226_MV_PER_CODE_X1000) + 500000ULL) /
                      1000000ULL);
  frontend_gain = AD9226_GetFrontendGain();
  return (amp_mv + (frontend_gain / 2U)) / frontend_gain;
}

void HAL_DCMI_FrameEventCallback(DCMI_HandleTypeDef *hdcmi)
{
  if ((ad9226_dcmi == NULL) || (hdcmi != ad9226_dcmi))
  {
    return;
  }

  if (ad9226_capture_ok == 0U)
  {
    if (hdcmi->DMA_Handle != NULL)
    {
      ad9226_status.dma_remaining = __HAL_DMA_GET_COUNTER(hdcmi->DMA_Handle);
    }

    if (ad9226_status.dma_remaining == 0U)
    {
      AD9226_StopCapture(0U);
      ad9226_capture_ok = 1U;
      ad9226_status.frame_count++;
      ad9226_capture_done = 1U;
    }
  }
}

void HAL_DCMI_ErrorCallback(DCMI_HandleTypeDef *hdcmi)
{
  if ((ad9226_dcmi == NULL) || (hdcmi != ad9226_dcmi))
  {
    return;
  }

  if (hdcmi->DMA_Handle != NULL)
  {
    ad9226_status.dma_remaining = __HAL_DMA_GET_COUNTER(hdcmi->DMA_Handle);
  }

  ad9226_status.last_error = hdcmi->ErrorCode;
  ad9226_status.error_count++;

  if (((hdcmi->ErrorCode & HAL_DCMI_ERROR_OVR) != 0U) &&
      (ad9226_status.dma_remaining == 0U))
  {
    AD9226_StopCapture(0U);
    ad9226_capture_ok = 1U;
    ad9226_status.frame_count++;
  }
  else
  {
    AD9226_StopCapture(1U);
    ad9226_capture_ok = 0U;
  }

  ad9226_capture_done = 1U;
}
