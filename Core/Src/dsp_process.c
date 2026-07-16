/**
 * @file    dsp_process.c
 * @brief   THD 失真度测量 — DSP 信号处理
 *
 * 处理流程:
 *   ADC原始数据 → 转电压 → 去直流 → ×Hann窗 → FFT → 取幅度 → 找基波和谐波 → 算THD
 *
 * 依赖: CMSIS-DSP (arm_math.h), main.h (FFT_SIZE, SAMPLE_RATE)
 */

#include "dsp_process.h"
#include <math.h>
#include <stdio.h>

/* ── 内部函数声明 ─────────────────────────────────────────── */
static void RemoveDC(float32_t *buf, int n);
static void ApplyWindow(float32_t *buf, float32_t *win, int n);
static void ComputeMagnitude(float32_t *fft_out, float32_t *mag, int n);
static int  FindPeak(float32_t *mag, int n, float min_freq, float max_freq);
static float InterpPeakFreq(float32_t *mag, int bin, int n);

/* ── 谱平均累加器 ─────────────────────────────────────────── */
static float32_t mag_accum[FFT_SIZE / 2 + 1];  /* 幅度谱累加缓冲 (~8KB) */
static int       accum_count = 0;              /* 已累加帧数 */

/* ══════════════════════════════════════════════════════════════
 *  GenHannWindow — 预计算 Hann 窗系数
 *
 *  公式: w[n] = 0.5 - 0.5·cos(2π·n / (N-1))
 *
 *  为什么预计算: cosf 是慢函数（~100 CPU 周期），4096 次调用 =
 *  40 万个周期。预计算一次存到数组里，以后每次测量直接乘就行。
 *
 *  结果写入全局数组 hann_window[]
 * ══════════════════════════════════════════════════════════════ */
void GenHannWindow(void)
{
    for (int n = 0; n < FFT_SIZE; n++)
    {
        hann_window[n] = 0.5f - 0.5f * cosf(2.0f * M_PI * n / (FFT_SIZE - 1));
    }
}

/* ══════════════════════════════════════════════════════════════
 *  RemoveDC — 去直流分量
 *
 *  为什么: ADC 输入信号偏置在 Vref/2 ≈ 1.65V，对应 ADC 值 ~2048。
 *         FFT 的 bin0 会吃掉这个直流，不如提前减掉均值，让频谱干净。
 *  方法:  先算全部采样点的平均值，然后每个点减去均值。
 * ══════════════════════════════════════════════════════════════ */
static void RemoveDC(float32_t *buf, int n)
{
    float32_t mean = 0.0f;
    for (int i = 0; i < n; i++) mean += buf[i];
    mean /= n;
    for (int i = 0; i < n; i++) buf[i] -= mean;
}

/* ══════════════════════════════════════════════════════════════
 *  ApplyWindow — 施加窗函数
 *
 *  为什么: 题目强制要求。不加窗的话，信号在 FFT 窗口边界的截断
 *         会产生频谱泄漏 → 谐波幅度测不准。
 *  操作:  buf[i] *= win[i]，逐点相乘。窗口本身在 main 里预计算好了。
 * ══════════════════════════════════════════════════════════════ */
static void ApplyWindow(float32_t *buf, float32_t *win, int n)
{
    for (int i = 0; i < n; i++) buf[i] *= win[i];
}

/* ══════════════════════════════════════════════════════════════
 *  ComputeMagnitude — 从 FFT 复数输出计算幅度谱
 *
 *  CMSIS-DSP 的 RFFT 输出格式: {Re[0], Re[1], Im[1], Re[2], Im[2], ...}
 *  即 bin0 只有实部, bin1~binN/2-1 实部/虚部交错存储。
 *
 *  mag[i] = sqrt(Re[i]² + Im[i]²)   (i ≥ 1)
 *  mag[0] = |Re[0]|                 (直流分量)
 * ══════════════════════════════════════════════════════════════ */
static void ComputeMagnitude(float32_t *fft_out, float32_t *mag, int n)
{
    mag[0] = fabsf(fft_out[0]);                       /* DC 分量 */
    for (int i = 1; i < n / 2; i++)
    {
        float32_t re = fft_out[2 * i];                /* 实部 */
        float32_t im = fft_out[2 * i + 1];            /* 虚部 */
        mag[i] = sqrtf(re * re + im * im);
    }
    mag[n / 2] = fabsf(fft_out[1]);                   /* Nyquist bin */
}

/* ══════════════════════════════════════════════════════════════
 *  FindPeak — 在指定频率范围内找到幅度最大的 bin
 *
 *  freq = bin * (Fs / N) → bin = freq * N / Fs
 *  返回峰值对应的 bin 索引。
 * ══════════════════════════════════════════════════════════════ */
static int FindPeak(float32_t *mag, int n, float min_freq, float max_freq)
{
    int    bin_min = (int)(min_freq * n / SAMPLE_RATE);
    int    bin_max = (int)(max_freq * n / SAMPLE_RATE);
    if (bin_min < 0) bin_min = 0;
    if (bin_max >= n / 2) bin_max = n / 2 - 1;

    int    peak_bin = bin_min;
    float  peak_val = mag[bin_min];

    for (int i = bin_min + 1; i <= bin_max; i++)
    {
        if (mag[i] > peak_val)
        {
            peak_val = mag[i];
            peak_bin = i;
        }
    }

    return peak_bin;
}

/* ══════════════════════════════════════════════════════════════
 *  InterpPeakFreq — 峰值频率插值（单位: bin，含小数）
 * ══════════════════════════════════════════════════════════════ */
static float InterpPeakFreq(float32_t *mag, int bin, int n)
{
    if (bin <= 0 || bin >= n / 2 - 1) return (float)bin;

    float b = mag[bin];
    if (b <= 0.0f) return (float)bin;

    /* Hann 窗双谱线插值（解析解，比抛物线准）:
     * α = 次大邻居/峰值, δ = (2α−1)/(α+1)
     * 验证: 恰好在 bin 上时邻居=0.5×峰 → δ=0;
     *       正好落在两 bin 中间时邻居=峰 → δ=0.5 */
    float delta;
    if (mag[bin + 1] >= mag[bin - 1])
    {
        float alpha = mag[bin + 1] / b;
        delta = (2.0f * alpha - 1.0f) / (alpha + 1.0f);
    }
    else
    {
        float alpha = mag[bin - 1] / b;
        delta = -(2.0f * alpha - 1.0f) / (alpha + 1.0f);
    }

    if (delta > 0.5f) delta = 0.5f;
    if (delta < -0.5f) delta = -0.5f;

    return (float)bin + delta;
}

/* ══════════════════════════════════════════════════════════════
 *  HannAmpCorr — Hann 窗 scalloping 幅度修正系数（解析解）
 *
 *  真实频率偏离 bin 中心 δ (∈[-0.5,0.5]) 时，该 bin 读数被压低为
 *  W(δ) = sin(πδ)/(πδ) · 1/(1−δ²)，返回其倒数作为修正系数:
 *      corr(δ) = πδ(1−δ²)/sin(πδ)     (δ=0 → 1, δ=0.5 → 1.178)
 *
 *  为什么不用 ±3bin 能量法(RSS): RSS 窗口宽 7 bin，低频时(f0≈2kHz
 *  基波 bin≈4)相邻谱峰间隔只有 4 bin，窗口会罩住邻峰主瓣裙边 →
 *  恒定鬼谐波(实测鬼 H2=0.46)。单 bin + 解析修正只读 1 个 bin，
 *  邻峰影响只剩 -30dB 以下的旁瓣泄漏。
 * ══════════════════════════════════════════════════════════════ */
static float HannAmpCorr(float delta)
{
    float ad = fabsf(delta);
    if (ad < 1e-4f) return 1.0f;
    float pd = M_PI * ad;
    return pd * (1.0f - ad * ad) / sinf(pd);
}

/* ══════════════════════════════════════════════════════════════
 *  THD_Process — 主处理入口
 *
 *  调用顺序:  ADC原始 → 转float → 去DC → 加窗 → FFT → 幅度 → 找峰 → THD
 *
 *  返回值: THD_Result 结构体，包含所有测量结果
 * ══════════════════════════════════════════════════════════════ */
THD_Result THD_Process(void)
{
    THD_Result result = {0};

    /* ── 第1步: ADC 原始值 → 浮点电压 ───────────────────── */
    /* ADC 12-bit: 0→0V, 4095→3.3V。
     * 但我们最后算的是"比值"（谐波/基波），所以不需要真正转成 V，
     * 直接用 ADC 码值即可——比值会自动消掉换算系数。
     * 这里只做 int→float 转换。 */
    for (int i = 0; i < FFT_SIZE; i++)
    {
        signal_buf[i] = (float32_t)adc_raw[i];
    }

    /* ── 第2步: 去直流 ─────────────────────────────────── */
    RemoveDC(signal_buf, FFT_SIZE);

    /* ── 第3步: 加 Hann 窗 ────────────────────────────── */
    ApplyWindow(signal_buf, hann_window, FFT_SIZE);

    /* ── 第4步: 实数 FFT ──────────────────────────────── */
    arm_rfft_fast_f32(&rfft_inst, signal_buf, fft_output, 0);
    /* 参数说明:
     *   &rfft_inst  — FFT 实例（含旋转因子）
     *   signal_buf  — 输入（加窗后的实数信号，处理后会被覆盖）
     *   fft_output  — 输出（复数，交错实部/虚部）
     *   0           — 0=正向FFT, 1=逆向FFT
     */

    /* ── 第5步: 复数 → 幅度谱 ──────────────────────────── */
    ComputeMagnitude(fft_output, fft_magnitude, FFT_SIZE);

    /* ── 第5.5步: 谱累加平均 ───────────────────────────── */
    /* 单帧谱估计的谐波幅值被噪声底调制，THD 帧间波动可达 3 倍。
     * 对 AVG_FRAMES 帧幅度谱累加平均，噪声方差降 1/N（幅值 √N 倍），
     * 攒不满 N 帧时提前返回 ready=0，主循环跳过打印。 */
    for (int i = 0; i <= FFT_SIZE / 2; i++)
    {
        mag_accum[i] += fft_magnitude[i];
    }
    accum_count++;

    if (accum_count < AVG_FRAMES)
    {
        result.ready = 0;
        return result;          /* 还在累加，无有效结果 */
    }

    /* 攒满了: 平均谱写回 fft_magnitude，后续分析直接复用原逻辑 */
    for (int i = 0; i <= FFT_SIZE / 2; i++)
    {
        fft_magnitude[i] = mag_accum[i] / (float32_t)AVG_FRAMES;
        mag_accum[i] = 0.0f;
    }
    accum_count = 0;
    result.ready = 1;

    /* ── 第6步: 找到基波 ───────────────────────────────── */
    /* 基频范围 1kHz ~ 100kHz，按 bin 宽度放宽一点搜索 */
    float bin_width = SAMPLE_RATE / FFT_SIZE;  /* ≈ 488 Hz */
    int fund_bin = FindPeak(fft_magnitude, FFT_SIZE,
                            1000.0f - bin_width,     /* 最低约 500Hz */
                            100000.0f + bin_width);  /* 最高约 100.5kHz */

    /* 抛物线插值得到带小数的基波 bin 位置 —
     * f0 显示精度从 ±244Hz 提高到 ~Hz 级，
     * 谐波定位也必须用它（整数 bin 的误差会随谐波次数 ×h 放大） */
    float fund_bin_f = InterpPeakFreq(fft_magnitude, fund_bin, FFT_SIZE);

    result.fund_freq = fund_bin_f * bin_width;

    /* 基波幅度: 峰值 bin 读数 × Hann 解析修正 */
    {
        float delta = fund_bin_f - (float)fund_bin;
        result.fund_pp = fft_magnitude[fund_bin] * HannAmpCorr(delta);
    }

    /* ── 第7步: 找到 2~5 次谐波 ────────────────────────── */
    float sum_harm_sq = 0.0f;  /* 谐波平方和，用于 THD */

    for (int h = 2; h <= 5; h++)
    {
        /* 谐波精确位置 = h × 基波小数 bin（谐波频率是基波的严格整数倍） */
        float h_bin_f = fund_bin_f * (float)h;
        int   h_center = (int)(h_bin_f + 0.5f);

        if (h_center >= FFT_SIZE / 2) continue;  /* 超过 Nyquist，跳过 */

        /* 单 bin 读数 × 该位置的 scalloping 修正 */
        float h_delta = h_bin_f - (float)h_center;
        float h_amp = fft_magnitude[h_center] * HannAmpCorr(h_delta);

        result.harm_pp[h - 2] = h_amp;
        result.harm_norm[h - 2] = h_amp / result.fund_pp;  /* 归一化: 谐波/基波 */

        sum_harm_sq += h_amp * h_amp;
    }

    /* ── 第8步: 计算 THD ────────────────────────────────── */
    if (result.fund_pp > 0.0f)
    {
        result.thd_percent = sqrtf(sum_harm_sq) / result.fund_pp * 100.0f;
    }
    else
    {
        result.thd_percent = -1.0f;  /* 无效 */
    }

    return result;
}
