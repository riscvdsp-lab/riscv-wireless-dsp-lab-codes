#include <stdio.h>
#include <stdint.h>
#include <math.h>
#ifdef ESP_PLATFORM
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#endif

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

#define SAMPLE_RATE_HZ  1000000.0f
#define SPS             8
#define PREAMBLE_SYMS   32
#define PAYLOAD_SYMS    128
#define TOTAL_SYMS      (PREAMBLE_SYMS + PAYLOAD_SYMS)
#define TOTAL_SAMPLES   (TOTAL_SYMS * SPS)
#define TX_AMPLITUDE    180.0f
#define FRAMES_PER_SNR  20

static const float QPSK_I[4] = {  0.70710678f, -0.70710678f, -0.70710678f,  0.70710678f };
static const float QPSK_Q[4] = {  0.70710678f,  0.70710678f, -0.70710678f, -0.70710678f };
static const uint8_t GRAY_BITS[4] = { 0b00, 0b01, 0b11, 0b10 };

static uint32_t g_rng = 0x12345678u;
static float rand_u01(void) {
    uint32_t x = g_rng;
    x ^= x << 13; x ^= x >> 17; x ^= x << 5;
    g_rng = x;
    return ((float)(x & 0xFFFFFFu) + 1.0f) / 16777217.0f;
}

static void rand_awgn(float sigma, float *ni, float *nq) {
    float r = sigma * sqrtf(-2.0f * logf(rand_u01()));
    float th = 2.0f * M_PI * rand_u01();
    *ni = r * cosf(th); *nq = r * sinf(th);
}

static inline int16_t clamp_s10(float v) {
    int32_t x = (int32_t)lrintf(v);
    return (x > 511) ? 511 : (x < -512 ? -512 : (int16_t)x);
}

static uint8_t slice_qpsk(float i, float q) {
    if (i >= 0 && q >= 0) return 0;
    if (i <  0 && q >= 0) return 1;
    if (i <  0 && q <  0) return 2;
    return 3;
}

static uint8_t tx_syms[TOTAL_SYMS];
static float rx_i[TOTAL_SAMPLES], rx_q[TOTAL_SAMPLES];

static void run_one_frame(float cfo_hz, float snr_db, int *out_err, float *out_evm_err) {
    float snr_lin = powf(10.0f, snr_db / 10.0f);
    float sigma   = sqrtf((TX_AMPLITUDE * TX_AMPLITUDE / snr_lin) * 0.5f);
    float omega   = 2.0f * M_PI * (cfo_hz / SAMPLE_RATE_HZ);

    for (int s = 0; s < TOTAL_SYMS; s++) tx_syms[s] = (uint8_t)((s * 7 + 1) & 0x03);
    for (int s = 0; s < TOTAL_SYMS; s++) {
        float ti = QPSK_I[tx_syms[s]] * TX_AMPLITUDE, tq = QPSK_Q[tx_syms[s]] * TX_AMPLITUDE;
        for (int k = 0; k < SPS; k++) {
            int n = s * SPS + k;
            float ph = omega * (float)n + 0.85f;
            float ni, nq; rand_awgn(sigma, &ni, &nq);
            rx_i[n] = (float)clamp_s10(ti * cosf(ph) - tq * sinf(ph) + ni + 28.0f);
            rx_q[n] = (float)clamp_s10(ti * sinf(ph) + tq * cosf(ph) + nq - 19.0f);
        }
    }
    float si = 0, sq = 0;
    for (int n = 0; n < TOTAL_SAMPLES; n++) { si += rx_i[n]; sq += rx_q[n]; }
    si /= TOTAL_SAMPLES; sq /= TOTAL_SAMPLES;
    for (int n = 0; n < TOTAL_SAMPLES; n++) { rx_i[n] -= si; rx_q[n] -= sq; }

    float zi[PREAMBLE_SYMS], zq[PREAMBLE_SYMS];
    for (int s = 0; s < PREAMBLE_SYMS; s++) {
        float ai = 0, aq = 0;
        for (int k = 0; k < SPS; k++) { ai += rx_i[s * SPS + k]; aq += rx_q[s * SPS + k]; }
        ai /= SPS; aq /= SPS;
        float pi = QPSK_I[tx_syms[s]], pq = QPSK_Q[tx_syms[s]];
        zi[s] = ai * pi + aq * pq; zq[s] = aq * pi - ai * pq;
    }
    float ci = 0, cq = 0;
    for (int s = 1; s < PREAMBLE_SYMS; s++) {
        ci += zi[s] * zi[s - 1] + zq[s] * zq[s - 1];
        cq += zq[s] * zi[s - 1] - zi[s] * zq[s - 1];
    }
    float w_smp = atan2f(cq, ci) / SPS;
    float phi_i = 0, phi_q = 0;
    for (int s = 0; s < PREAMBLE_SYMS; s++) {
        float n_mid = (float)(s * SPS) + 0.5f * (SPS - 1);
        float c = cosf(-w_smp * n_mid), sn = sinf(-w_smp * n_mid);
        phi_i += zi[s] * c - zq[s] * sn; phi_q += zi[s] * sn + zq[s] * c;
    }
    float phi0 = atan2f(phi_q, phi_i);

    int err = 0; float evm_sum = 0;
    for (int s = PREAMBLE_SYMS; s < TOTAL_SYMS; s++) {
        float sym_i = 0, sym_q = 0;
        for (int k = 0; k < SPS; k++) {
            int n = s * SPS + k;
            float ang = -(w_smp * (float)n + phi0);
            sym_i += rx_i[n] * cosf(ang) - rx_q[n] * sinf(ang);
            sym_q += rx_i[n] * sinf(ang) + rx_q[n] * cosf(ang);
        }
        float ni = (sym_i / SPS) / TX_AMPLITUDE, nq = (sym_q / SPS) / TX_AMPLITUDE;
        uint8_t d = GRAY_BITS[slice_qpsk(ni, nq)] ^ GRAY_BITS[tx_syms[s]];
        err += (d & 1) + ((d >> 1) & 1);
        float ei = ni - QPSK_I[tx_syms[s]], eq = nq - QPSK_Q[tx_syms[s]];
        evm_sum += ei * ei + eq * eq;
    }
    *out_err += err;
    *out_evm_err += evm_sum;
}

static void run_week11(void) {
    printf("SNR_dB,BER,EVM_dB,EVM_pct\n");
    for (int snr = 0; snr <= 16; snr += 2) {
        int total_err = 0; float evm_sum = 0.0f;
        for (int f = 0; f < FRAMES_PER_SNR; f++) {
            run_one_frame(3500.0f, (float)snr, &total_err, &evm_sum);
        }
        float ber = (float)total_err / (float)(FRAMES_PER_SNR * PAYLOAD_SYMS * 2);
        float evm_rms = sqrtf(evm_sum / (float)(FRAMES_PER_SNR * PAYLOAD_SYMS));
        printf("%d,%.6f,%.2f,%.1f\n", snr, ber, 20.0f * log10f(evm_rms + 1e-12f), evm_rms * 100.0f);
    }
}

#ifdef ESP_PLATFORM
void app_main(void) { run_week11(); }
#else
int main(void) { run_week11(); return 0; }
#endif
