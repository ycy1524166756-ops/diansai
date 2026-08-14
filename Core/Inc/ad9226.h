#ifndef AD9226_H
#define AD9226_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx_hal.h"

#define AD9226_CAPTURE_WORDS 4096U
#define AD9226_SAMPLES_PER_WORD 2U
#define AD9226_TOTAL_SAMPLES (AD9226_CAPTURE_WORDS * AD9226_SAMPLES_PER_WORD)
#define AD9226_ADC_MAX_CODE 0x0FFFU

typedef enum
{
  /* 不滤波，主要用于调试原始采样。 */
  AD9226_FILTER_NONE = 0U,
  /* 轻量滤波：只去除孤立尖峰，用于Ua/Ub普通测量。 */
  AD9226_FILTER_LIGHT = 1U,
  /* 第三问抗干扰滤波：尖峰剔除 + 750kHz低通。 */
  AD9226_FILTER_ANTI_J = 2U
} AD9226_FilterMode;

typedef enum
{
  /* Ua: 基频按10kHz~100kHz搜索，频谱分量最高到200kHz。 */
  AD9226_SIGNAL_UA = 0U,
  /* Ub/Ub+uJ: 基频按10kHz~250kHz搜索，频谱分量最高到500kHz。 */
  AD9226_SIGNAL_UB = 1U
} AD9226_SignalMode;

typedef struct
{
  /* 一帧采样中的原始码值范围和换算后的电压参数。 */
  uint32_t min_sample;
  uint32_t max_sample;
  uint32_t vpp_sample;
  uint32_t vpp_mv;
  uint32_t vrms_mv;
  /* 触发点和周期信息，用于1T/3T波形截取。 */
  uint32_t trigger_index;
  uint32_t trigger_level;
  uint32_t measure_hysteresis;
  uint32_t measure_valid;
  uint32_t cycle_count;
  uint32_t period_samples;
  uint32_t period_samples_x1000;
  uint32_t frequency_hz;
  uint32_t frequency_milli_hz;
  uint32_t period_us;
  uint32_t period_ns;
  /* 基波和两个主要谐波的幅值、频率。 */
  uint32_t fundamental_amp_mv;
  uint32_t harmonic1_order;
  uint32_t harmonic1_freq_hz;
  uint32_t harmonic1_amp_mv;
  uint32_t harmonic2_order;
  uint32_t harmonic2_freq_hz;
  uint32_t harmonic2_amp_mv;
} AD9226_Measurement;

typedef struct
{
  volatile uint32_t frame_count;
  volatile uint32_t error_count;
  volatile uint32_t last_error;
  volatile uint32_t start_status;
  volatile uint32_t dma_remaining;
  volatile uint32_t otr_state;
  volatile uint32_t fake_sync_count;
  volatile uint32_t fake_sync_timeout_count;
  volatile uint32_t dma_complete_count;
  volatile uint32_t trigger_found_count;
  volatile uint32_t trigger_missed_count;
} AD9226_Status;

/* 初始化AD9226采样驱动，内部使用DCMI+DMA采集并口数据。 */
void AD9226_Init(DCMI_HandleTypeDef *hdcmi);
/* 选择当前被测信号类型，用于限制基频和谐波分析范围。 */
void AD9226_SetSignalMode(AD9226_SignalMode mode);
AD9226_SignalMode AD9226_GetSignalMode(void);
/* 设置下一帧分析使用的滤波模式。 */
void AD9226_SetFilterMode(AD9226_FilterMode mode);
AD9226_FilterMode AD9226_GetFilterMode(void);
/* 处理一帧采样；返回1表示有新测量结果可刷新显示。 */
uint32_t AD9226_Process(void);
/* 读取采样点；滤波完成后返回滤波后的数据。 */
uint32_t AD9226_GetSample(uint32_t sample_index);
/* 根据基频扫描并计算两个主要谐波。 */
void AD9226_AnalyzeHarmonics(void);
/* 获取最近一次测量结果。 */
const AD9226_Measurement *AD9226_GetMeasurement(void);
const AD9226_Status *AD9226_GetStatus(void);

#ifdef __cplusplus
}
#endif

#endif
