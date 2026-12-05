#include <stdio.h>
#include <stdint.h>
#include <string.h>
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
#define MAX_MSG_BYTES   64
#define MAX_SYMS        (PREAMBLE_SYMS + MAX_MSG_BYTES * 4)
#define MAX_SAMPLES     (MAX_SYMS * SPS)
#define TX_AMPLITUDE    180.0f

static const float QPSK_I[4] = {  0.70710678f, -0.70710678f, -0.70710678f,  0.70710678f };
static const float QPSK_Q[4] = {  0.70710678f,  0.70710678f, -0.70710678f, -0.70710678f };
static const uint8_t GRAY_BITS[4] = { 0b00, 0b01, 0b11, 0b10 };

static inline uint8_t bits_to_gray_idx(int b1, int b0) {
    if (b1 == 0 && b0 == 0) return 0;
    if (b1 == 0 && b0 == 1) return 1;
    if (b1 == 1 && b0 == 1) return 2;
    return 3;
}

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

static uint8_t tx_syms[MAX_SYMS];
static float rx_i[MAX_SAMPLES], rx_q[MAX_SAMPLES];
static char rx_msg[MAX_MSG_BYTES + 1];

static void run_capstone_radio(const char *msg, float snr_db, float cfo_hz) {
    int msg_len = (int)strlen(msg);
    if (msg_len > MAX_MSG_BYTES) msg_len = MAX_MSG_BYTES;
    int payload_syms = msg_len * 4;
    int total_syms = PREAMBLE_SYMS + payload_syms;
    int total_samples = total_syms * SPS;

    for (int s = 0; s < PREAMBLE_SYMS; s++) tx_syms[s] = (uint8_t)((s * 7 + 1) & 0x03);
    int idx = PREAMBLE_SYMS;
    for (int c = 0; c < msg_len; c++) {
        uint8_t ch = (uint8_t)msg[c];
        for (int sh = 6; sh >= 0; sh -= 2) {
            tx_syms[idx++] = bits_to_gray_idx((ch >> (sh + 1)) & 1, (ch >> sh) & 1);
        }
    }

    float snr_lin = powf(10.0f, snr_db / 10.0f);
    float sigma = sqrtf((TX_AMPLITUDE * TX_AMPLITUDE / snr_lin) * 0.5f);
    float omega = 2.0f * M_PI * (cfo_hz / SAMPLE_RATE_HZ);
    for (int s = 0; s < total_syms; s++) {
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
    for (int n = 0; n < total_samples; n++) { si += rx_i[n]; sq += rx_q[n]; }
    si /= total_samples; sq /= total_samples;
    for (int n = 0; n < total_samples; n++) { rx_i[n] -= si; rx_q[n] -= sq; }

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

    int bit_err = 0;
    float evm_sum = 0.0f;
    memset(rx_msg, 0, sizeof(rx_msg));
    for (int c = 0; c < msg_len; c++) {
        uint8_t byte_val = 0;
        for (int q = 0; q < 4; q++) {
            int s = PREAMBLE_SYMS + c * 4 + q;
            float sym_i = 0, sym_q = 0;
            for (int k = 0; k < SPS; k++) {
                int n = s * SPS + k;
                float ang = -(w_smp * (float)n + phi0);
                sym_i += rx_i[n] * cosf(ang) - rx_q[n] * sinf(ang);
                sym_q += rx_i[n] * sinf(ang) + rx_q[n] * cosf(ang);
            }
            float ni = (sym_i / SPS) / TX_AMPLITUDE, nq = (sym_q / SPS) / TX_AMPLITUDE;
            uint8_t rx_idx = slice_qpsk(ni, nq);
            byte_val = (uint8_t)((byte_val << 2) | GRAY_BITS[rx_idx]);
            uint8_t d = GRAY_BITS[rx_idx] ^ GRAY_BITS[tx_syms[s]];
            bit_err += (d & 1) + ((d >> 1) & 1);
            float ei = ni - QPSK_I[tx_syms[s]], eq = nq - QPSK_Q[tx_syms[s]];
            evm_sum += ei * ei + eq * eq;
        }
        rx_msg[c] = (byte_val >= 32 && byte_val <= 126) ? (char)byte_val : '.';
    }
    float evm_rms = sqrtf(evm_sum / (float)payload_syms);
    float est_cfo = (w_smp * SAMPLE_RATE_HZ) / (2.0f * M_PI);
    printf("[SNR=%4.1f dB | CFO_est=%+7.1f Hz] TX=\"%s\" -> RX=\"%s\" | Err=%d/%d bits | EVM=%.2f dB\n",
           snr_db, est_cfo, msg, rx_msg, bit_err, msg_len * 8, 20.0f * log10f(evm_rms + 1e-12f));
}

static void run_week12(void) {
    const char *my_msg = "HELLO ESP32-S31 DSP!";
    printf("=== WEEK 12 Capstone Track B: Digital Text Radio ===\n");
    run_capstone_radio(my_msg, 16.0f, 3500.0f);
    run_capstone_radio(my_msg, 12.0f, -8000.0f);
    run_capstone_radio(my_msg,  0.0f, 3500.0f);
}

#ifdef ESP_PLATFORM
void app_main(void) { run_week12(); }
#else
int main(void) { run_week12(); return 0; }
#endif