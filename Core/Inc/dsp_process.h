#ifndef DSP_PROCESS_H
#define DSP_PROCESS_H

#include <stdint.h>
#include "arm_math.h"

/* ── 测量参数 ─────────────────────────────────────────────── */
#define FFT_SIZE    4096
#define SAMPLE_RATE 2000000.0f   /* 2MHz */
#define AVG_FRAMES  8            /* 谱平均帧数: 噪声降 √8≈2.8倍, 响应 ~8帧 */

/* ── 结果结构体 ───────────────────────────────────────────── */
typedef struct {
    int       ready;           /* 1=攒满AVG_FRAMES帧,结果有效; 0=还在累加 */
    float32_t fund_freq;       /* 基波频率 (Hz)           */
    float32_t fund_pp;         /* 基波峰峰值 (相对值)     */
    float32_t harm_pp[4];      /* 2~5次谐波峰峰值        */
    float32_t harm_norm[4];    /* 2~5次谐波归一化幅度    */
    float32_t thd_percent;     /* THD (%)                 */
} THD_Result;

/* ── 全局缓冲区和句柄（在 main.c 中定义） ───────────────── */
extern uint16_t                     adc_raw[FFT_SIZE];
extern float32_t                    signal_buf[FFT_SIZE];
extern float32_t                    fft_output[FFT_SIZE * 2];
extern float32_t                    fft_magnitude[FFT_SIZE];
extern float32_t                    hann_window[FFT_SIZE];
extern arm_rfft_fast_instance_f32   rfft_inst;

/* ── API ──────────────────────────────────────────────────── */
void   GenHannWindow(void);
THD_Result THD_Process(void);

#endif /* DSP_PROCESS_H */
