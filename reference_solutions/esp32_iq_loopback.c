/*
 * esp32_iq_loopback.c
 *
 * 교육용 ESP32 단일 보드 Raw I/Q 디지털 루프백(TX -> 가상 RF 채널 -> RX) 예제
 *
 * - ESP-SDR 표준 32비트 덤프 워드 포맷 준수:
 *     Bits 31..28 : AGC FSM 메타데이터 (4-bit)
 *     Bits 27..20 : RX 이득 인덱스 (8-bit)
 *     Bits 19..10 : Signed 10-bit I 샘플 (-512 ~ +511, 2의 보수)
 *     Bits  9.. 0 : Signed 10-bit Q 샘플 (-512 ~ +511, 2의 보수)
 *
 * - 빌드 방법:
 *   1) ESP-IDF (ESP32 / S3 / C3 / C6 등): main/esp32_iq_loopback.c 로 복사 후 `idf.py build flash monitor`
 *   2) PC 사전 검증 (gcc): `gcc -Wall -Wextra -O2 esp32_iq_loopback.c -lm -o loopback && ./loopback`
 */

#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#ifdef ESP_PLATFORM
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
static const char *TAG = "IQ_LOOPBACK";
#define LOGI(fmt, ...) ESP_LOGI(TAG, fmt, ##__VA_ARGS__)
#else
#define LOGI(fmt, ...) printf("[IQ_LOOPBACK] " fmt "\n", ##__VA_ARGS__)
#endif

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* =========================================================================
 * 1. 실험 파라미터 (교육용으로 값을 바꿔가며 BER / EVM 변화를 관찰하세요)
 * ========================================================================= */
#define SAMPLE_RATE_HZ      1000000.0f  /* 가상 기저대역 샘플링 속도: 1 MSa/s */
#define SAMPLES_PER_SYM     8           /* 심볼당 샘플 수 (심볼 속도 = 125 kSym/s) */
#define PREAMBLE_SYMS       32          /* 동기화 및 CFO 추정용 기지(known) 프리앰블 */
#define PAYLOAD_SYMS        128         /* QPSK 페이로드 심볼 수 (= 256 비트) */
#define TOTAL_SYMS          (PREAMBLE_SYMS + PAYLOAD_SYMS)
#define TOTAL_SAMPLES       (TOTAL_SYMS * SAMPLES_PER_SYM)

#define TX_AMPLITUDE        180.0f      /* 10비트(-512~+511) 내 여유를 둔 TX 진폭 */
#define SIM_CFO_HZ          3500.0f     /* 가상 크리스탈 주파수 오프셋 (+3.5 kHz) */
#define SIM_INIT_PHASE_RAD  0.85f       /* 가상 초기 반송파 위상 오프셋 (rad) */
#define SIM_DC_OFFSET_I     28.0f       /* 가상 LO 직류 누설 (I 축) */
#define SIM_DC_OFFSET_Q     -19.0f      /* 가상 LO 직류 누설 (Q 축) */
#define SIM_SNR_DB          16.0f       /* 가상 채널 SNR (dB) */

/* =========================================================================
 * 2. ESP-SDR 32비트 I/Q 워드 패킹 / 언패킹 유틸리티
 * ========================================================================= */
static inline int16_t clamp_s10(float val) {
    int32_t v = (int32_t)lrintf(val);
    if (v > 511)  return 511;
    if (v < -512) return -512;
    return (int16_t)v;
}

/* 10비트 부호 있는 I/Q를 ESP-SDR 32비트 워드로 패킹 */
static inline uint32_t pack_espsdr_word(int16_t i_s10, int16_t q_s10,
                                        uint8_t gain_idx, uint8_t agc_state) {
    uint32_t i_field = ((uint32_t)(i_s10 & 0x3FF)) << 10;
    uint32_t q_field = ((uint32_t)(q_s10 & 0x3FF));
    uint32_t g_field = ((uint32_t)gain_idx) << 20;
    uint32_t a_field = ((uint32_t)(agc_state & 0x0F)) << 28;
    return a_field | g_field | i_field | q_field;
}

/* ESP-SDR 32비트 워드에서 10비트 2의 보수 부호 확장(sign-extension) 언패킹 */
static inline void unpack_espsdr_word(uint32_t word, int16_t *i_out, int16_t *q_out) {
    int32_t raw_i = (int32_t)((word >> 10) & 0x3FF);
    int32_t raw_q = (int32_t)(word & 0x3FF);
    if (raw_i & 0x200) raw_i -= 1024; /* 10-bit sign bit (bit 9) 확장 */
    if (raw_q & 0x200) raw_q -= 1024;
    *i_out = (int16_t)raw_i;
    *q_out = (int16_t)raw_q;
}

/* 간단한 결정론적 PRNG + Box-Muller AWGN 생성기 */
static uint32_t g_rng_state = 0x12345678u;

static float rand_uniform_open(void) {
    /* xorshift32 */
    uint32_t x = g_rng_state;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    g_rng_state = x;
    return ((float)(x & 0x00FFFFFFu) + 1.0f) / 16777217.0f;
}

static void rand_awgn_pair(float sigma, float *n_i, float *n_q) {
    float u1 = rand_uniform_open();
    float u2 = rand_uniform_open();
    float r  = sigma * sqrtf(-2.0f * logf(u1));
    float th = 2.0f * (float)M_PI * u2;
    *n_i = r * cosf(th);
    *n_q = r * sinf(th);
}

/* =========================================================================
 * 3. 정적 메모리 버퍼 (ESP32 내부 SRAM에서 힙 파편화 방지)
 * ========================================================================= */
static uint8_t  tx_sym_idx[TOTAL_SYMS];     /* 각 심볼의 QPSK 인덱스 (0..3) */
static uint32_t tx_iq_buf[TOTAL_SAMPLES];   /* TX 생성 32비트 패킹 I/Q 버퍼 */
static uint32_t rx_iq_buf[TOTAL_SAMPLES];   /* 채널 통과 후 RX 수신 I/Q 버퍼 */
static float    rx_i_f[TOTAL_SAMPLES];      /* RX 복조용 부동소수점 작업 버퍼 */
static float    rx_q_f[TOTAL_SAMPLES];

/* Gray-coded QPSK 성상 매핑: 0->(+1,+1), 1->(-1,+1), 2->(-1,-1), 3->(+1,-1) */
static const float QPSK_I[4] = {  0.70710678f, -0.70710678f, -0.70710678f,  0.70710678f };
static const float QPSK_Q[4] = {  0.70710678f,  0.70710678f, -0.70710678f, -0.70710678f };
static const uint8_t GRAY_BITS[4] = { 0b00, 0b01, 0b11, 0b10 };

static uint8_t slice_qpsk(float i_val, float q_val) {
    if (i_val >= 0.0f && q_val >= 0.0f) return 0;
    if (i_val <  0.0f && q_val >= 0.0f) return 1;
    if (i_val <  0.0f && q_val <  0.0f) return 2;
    return 3;
}

/* =========================================================================
 * 4. TX 단계: 프리앰블 + 페이로드 QPSK 변조 및 10비트 I/Q 패킹
 * ========================================================================= */
static void run_tx_modulator(void) {
    /* 프리앰블: 기지(known) 의사난수 시퀀스 (수신측과 약속된 패턴) */
    for (int s = 0; s < PREAMBLE_SYMS; s++) {
        tx_sym_idx[s] = (uint8_t)((s * 3 + 1) & 0x03);
    }
    /* 페이로드: 테스트 비트 패턴 */
    for (int s = PREAMBLE_SYMS; s < TOTAL_SYMS; s++) {
        tx_sym_idx[s] = (uint8_t)((s * 7 + 2) & 0x03);
    }

    /* 사각 펄스 오버샘플링(SPS=8) 후 10비트 정수 I/Q 패킹 */
    for (int s = 0; s < TOTAL_SYMS; s++) {
        int16_t i_s10 = clamp_s10(QPSK_I[tx_sym_idx[s]] * TX_AMPLITUDE);
        int16_t q_s10 = clamp_s10(QPSK_Q[tx_sym_idx[s]] * TX_AMPLITUDE);
        uint32_t word = pack_espsdr_word(i_s10, q_s10, 0, 0);
        for (int k = 0; k < SAMPLES_PER_SYM; k++) {
            tx_iq_buf[s * SAMPLES_PER_SYM + k] = word;
        }
    }
}

/* =========================================================================
 * 5. 가상 RF 채널 단계: CFO + 초기 위상 + AWGN + LO DC 오프셋 + 10비트 재양자화
 * ========================================================================= */
static void run_virtual_rf_channel(float cfo_hz, float snr_db) {
    /* 신호 전력 Ps = TX_AMPLITUDE^2, 복소 잡음 분산 = Ps / SNR_linear
     * 실수부(I)와 허수부(Q) 각각의 표준편차 sigma = sqrt(Pn / 2) */
    float signal_power = TX_AMPLITUDE * TX_AMPLITUDE;
    float snr_linear   = powf(10.0f, snr_db / 10.0f);
    float noise_sigma  = sqrtf((signal_power / snr_linear) * 0.5f);

    float omega = 2.0f * (float)M_PI * (cfo_hz / SAMPLE_RATE_HZ);
    uint32_t clipped_count = 0;

    for (int n = 0; n < TOTAL_SAMPLES; n++) {
        int16_t ti, tq;
        unpack_espsdr_word(tx_iq_buf[n], &ti, &tq);

        /* 1) CFO 및 초기 위상 회전 적용: r = s * exp(j*(omega*n + phi0)) */
        float phase = omega * (float)n + SIM_INIT_PHASE_RAD;
        float c = cosf(phase);
        float s = sinf(phase);
        float rot_i = (float)ti * c - (float)tq * s;
        float rot_q = (float)ti * s + (float)tq * c;

        /* 2) AWGN 잡음 + LO DC 오프셋 추가 */
        float ni, nq;
        rand_awgn_pair(noise_sigma, &ni, &nq);
        float ch_i = rot_i + ni + SIM_DC_OFFSET_I;
        float ch_q = rot_q + nq + SIM_DC_OFFSET_Q;

        /* 3) 수신측 10비트 ADC 양자화 및 포화(클리핑) 모사 */
        if (ch_i > 511.0f || ch_i < -512.0f || ch_q > 511.0f || ch_q < -512.0f) {
            clipped_count++;
        }
        int16_t ri = clamp_s10(ch_i);
        int16_t rq = clamp_s10(ch_q);

        /* ESP-SDR RX 덤프와 동일한 포맷(가상 Gain Index=32, AGC State=1)으로 저장 */
        rx_iq_buf[n] = pack_espsdr_word(ri, rq, 32, 1);
    }

    LOGI("가상 채널 적용 완료 | CFO=%+.1f Hz, SNR=%.1f dB, DC=(%+.0f,%+.0f), ADC 클리핑=%u 샘플",
         cfo_hz, snr_db, SIM_DC_OFFSET_I, SIM_DC_OFFSET_Q, (unsigned)clipped_count);
}

/* =========================================================================
 * 6. RX 복조 단계: 언패킹 -> DC 제거 -> 프리앰블 CFO/위상 추정 -> 복조/BER 검증
 * ========================================================================= */
static void run_rx_demodulator(void) {
    /* Step 1: 32비트 워드 언패킹 및 DC 오프셋 추정(전체 평균) */
    float sum_i = 0.0f, sum_q = 0.0f;
    for (int n = 0; n < TOTAL_SAMPLES; n++) {
        int16_t ri, rq;
        unpack_espsdr_word(rx_iq_buf[n], &ri, &rq);
        rx_i_f[n] = (float)ri;
        rx_q_f[n] = (float)rq;
        sum_i += rx_i_f[n];
        sum_q += rx_q_f[n];
    }
    float est_dc_i = sum_i / (float)TOTAL_SAMPLES;
    float est_dc_q = sum_q / (float)TOTAL_SAMPLES;

    for (int n = 0; n < TOTAL_SAMPLES; n++) {
        rx_i_f[n] -= est_dc_i;
        rx_q_f[n] -= est_dc_q;
    }

    /* Step 2: 프리앰블 구간 심볼 평균화 및 기지 심볼 제거(de-modulation)
     * z[s] = r_sym[s] * conj(p[s]) ≈ A * exp(j*(omega_sym * s + phi0)) */
    float z_i[PREAMBLE_SYMS];
    float z_q[PREAMBLE_SYMS];
    for (int s = 0; s < PREAMBLE_SYMS; s++) {
        float acc_i = 0.0f, acc_q = 0.0f;
        for (int k = 0; k < SAMPLES_PER_SYM; k++) {
            acc_i += rx_i_f[s * SAMPLES_PER_SYM + k];
            acc_q += rx_q_f[s * SAMPLES_PER_SYM + k];
        }
        acc_i /= (float)SAMPLES_PER_SYM;
        acc_q /= (float)SAMPLES_PER_SYM;

        float pi = QPSK_I[tx_sym_idx[s]];
        float pq = QPSK_Q[tx_sym_idx[s]];
        /* 복소 켤레 곱: (acc_i + j*acc_q) * (pi - j*pq) */
        z_i[s] = acc_i * pi + acc_q * pq;
        z_q[s] = acc_q * pi - acc_i * pq;
    }

    /* Step 3: 인접 심볼 간 위상차 자기상관(Lag-1 Autocorrelation)으로 CFO 추정 */
    float corr_i = 0.0f, corr_q = 0.0f;
    for (int s = 1; s < PREAMBLE_SYMS; s++) {
        /* z[s] * conj(z[s-1]) */
        corr_i += z_i[s] * z_i[s - 1] + z_q[s] * z_q[s - 1];
        corr_q += z_q[s] * z_i[s - 1] - z_i[s] * z_q[s - 1];
    }
    float est_omega_sym = atan2f(corr_q, corr_i);
    float est_omega_smp = est_omega_sym / (float)SAMPLES_PER_SYM;
    float est_cfo_hz    = est_omega_smp * SAMPLE_RATE_HZ / (2.0f * (float)M_PI);

    /* Step 4: 추정 CFO를 프리앰블에서 제거한 뒤 잔여 초기 위상(phi0) 추정 */
    float ph_acc_i = 0.0f, ph_acc_q = 0.0f;
    for (int s = 0; s < PREAMBLE_SYMS; s++) {
        float n_mid = (float)(s * SAMPLES_PER_SYM) + 0.5f * (float)(SAMPLES_PER_SYM - 1);
        float c = cosf(-est_omega_smp * n_mid);
        float sn = sinf(-est_omega_smp * n_mid);
        ph_acc_i += z_i[s] * c - z_q[s] * sn;
        ph_acc_q += z_i[s] * sn + z_q[s] * c;
    }
    float est_phi0 = atan2f(ph_acc_q, ph_acc_i);

    /* Step 5: 전체 프레임 CFO + 초기 위상 역회전(Derotation) 및 페이로드 복조 */
    int bit_errors = 0;
    int total_bits = PAYLOAD_SYMS * 2;
    float evm_err_sum = 0.0f;
    float evm_ref_sum = 0.0f;

    for (int s = PREAMBLE_SYMS; s < TOTAL_SYMS; s++) {
        float sym_i = 0.0f, sym_q = 0.0f;
        for (int k = 0; k < SAMPLES_PER_SYM; k++) {
            int n = s * SAMPLES_PER_SYM + k;
            float angle = -(est_omega_smp * (float)n + est_phi0);
            float c  = cosf(angle);
            float sn = sinf(angle);
            sym_i += rx_i_f[n] * c - rx_q_f[n] * sn;
            sym_q += rx_i_f[n] * sn + rx_q_f[n] * c;
        }
        sym_i /= (float)SAMPLES_PER_SYM;
        sym_q /= (float)SAMPLES_PER_SYM;

        /* 진폭 정규화 후 QPSK 판정 */
        float norm_i = sym_i / TX_AMPLITUDE;
        float norm_q = sym_q / TX_AMPLITUDE;
        uint8_t rx_sym = slice_qpsk(norm_i, norm_q);

        /* Gray 비트 오류 계산 */
        uint8_t diff = GRAY_BITS[rx_sym] ^ GRAY_BITS[tx_sym_idx[s]];
        bit_errors += (diff & 1) + ((diff >> 1) & 1);

        /* EVM 계산 */
        float ei = norm_i - QPSK_I[tx_sym_idx[s]];
        float eq = norm_q - QPSK_Q[tx_sym_idx[s]];
        evm_err_sum += ei * ei + eq * eq;
        evm_ref_sum += 1.0f; /* |QPSK_ref|^2 = 1.0 */
    }

    float ber = (float)bit_errors / (float)total_bits;
    float evm_rms = sqrtf(evm_err_sum / evm_ref_sum);
    float evm_db  = 20.0f * log10f(evm_rms + 1e-12f);

    LOGI("------------------------------------------------------------");
    LOGI("추정 DC 오프셋 : I=%+.2f (실제 %+.1f), Q=%+.2f (실제 %+.1f)",
         est_dc_i, SIM_DC_OFFSET_I, est_dc_q, SIM_DC_OFFSET_Q);
    LOGI("추정 CFO       : %+.2f Hz (실제 %+.1f Hz, 오차 %+.2f Hz)",
         est_cfo_hz, SIM_CFO_HZ, est_cfo_hz - SIM_CFO_HZ);
    LOGI("추정 초기 위상 : %+.3f rad (실제 %+.3f rad)",
         est_phi0, SIM_INIT_PHASE_RAD);
    LOGI("복조 성능      : BER = %.5f (%d / %d bits), EVM = %.2f dB (%.1f%%)",
         ber, bit_errors, total_bits, evm_db, evm_rms * 100.0f);
    LOGI("------------------------------------------------------------");
}

static void run_lab_experiment(void) {
    LOGI("=== ESP32 단일 보드 Raw I/Q 디지털 루프백 교육 실험 ===");
    run_tx_modulator();

    /* 1) 기본 설정(SNR 16 dB) 검증 */
    run_virtual_rf_channel(SIM_CFO_HZ, SIM_SNR_DB);
    run_rx_demodulator();

    /* 2) 저신호(SNR 2 dB) 비교 실험 */
    LOGI("=== 추가 비교: 저신호 환경 (SNR 2.0 dB) ===");
    run_virtual_rf_channel(SIM_CFO_HZ, 2.0f);
    run_rx_demodulator();
}

#ifdef ESP_PLATFORM
void app_main(void) {
    run_lab_experiment();
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(5000));
    }
}
#else
int main(void) {
    run_lab_experiment();
    return 0;
}
#endif
