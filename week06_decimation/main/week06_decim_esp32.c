#include <stdio.h>
#include <stdint.h>
#include <math.h>
#ifdef ESP_PLATFORM
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#else
#include <time.h>
static int64_t esp_timer_get_time(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000000LL + ts.tv_nsec / 1000LL;
}
#endif

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

#define N_IN        2048
#define DECIM_M     4
#define N_OUT       (N_IN / DECIM_M)
#define NUM_TAPS    15
#define FS_IN_MHZ   40.0f

static const float FIR_COEFFS[NUM_TAPS] = {
    0.000000f, 0.004037f, 0.017045f, 0.041145f, 0.075030f,
    0.112611f, 0.144517f, 0.161230f, 0.144517f, 0.112611f,
    0.075030f, 0.041145f, 0.017045f, 0.004037f, 0.000000f
};

static float in_i[N_IN], in_q[N_IN];
static float bad_i[N_OUT], bad_q[N_OUT];
static float good_i[N_OUT], good_q[N_OUT];

/* 필터 없이 M배 건너뛰기 (에일리어싱 발생) */
static void decimate_raw(const float *xi, const float *xq,
                         float *yi, float *yq, int n_in, int m) {
    int out_idx = 0;
    for (int i = 0; i < n_in; i += m) {
        yi[out_idx] = xi[i];
        yq[out_idx] = xq[i];
        out_idx++;
    }
}

/* 출력 시점(i += m)에서만 15-tap FIR 계산 -> 연산량 1/4 단축 */
static void fir_decimate(const float *xi, const float *xq,
                         float *yi, float *yq, int n_in, int m) {
    int out_idx = 0;
    for (int i = 0; i < n_in; i += m) {
        float acc_i = 0.0f, acc_q = 0.0f;
        for (int k = 0; k < NUM_TAPS; k++) {
            int idx = i - k;
            if (idx >= 0) {
                acc_i += xi[idx] * FIR_COEFFS[k];
                acc_q += xq[idx] * FIR_COEFFS[k];
            }
        }
        yi[out_idx] = acc_i;
        yq[out_idx] = acc_q;
        out_idx++;
    }
}

static float calc_rms(const float *vi, const float *vq, int start, int n) {
    float pwr = 0.0f;
    for (int i = start; i < n; i++) {
        pwr += vi[i] * vi[i] + vq[i] * vq[i];
    }
    return sqrtf(pwr / (float)(n - start));
}

static void run_week06(void) {
    for (int n = 0; n < N_IN; n++) {
        float t = (float)n / FS_IN_MHZ;
        in_i[n] = 100.0f * cosf(2.0f * M_PI * 1.5f * t) + 90.0f * cosf(2.0f * M_PI * 7.0f * t);
        in_q[n] = 100.0f * sinf(2.0f * M_PI * 1.5f * t) + 90.0f * sinf(2.0f * M_PI * 7.0f * t);
    }

    decimate_raw(in_i, in_q, bad_i, bad_q, N_IN, DECIM_M);

    int64_t t0 = esp_timer_get_time();
    fir_decimate(in_i, in_q, good_i, good_q, N_IN, DECIM_M);
    int64_t dt_us = esp_timer_get_time() - t0;

    float rms_bad = calc_rms(bad_i, bad_q, 4, N_OUT);
    float rms_good = calc_rms(good_i, good_q, 4, N_OUT);

    printf("=== ESP32-S31 4x Decimation (40 -> 10 MSa/s) ===\n");
    printf("Input: %d -> Output: %d samples | Elapsed: %lld us\n", N_IN, N_OUT, (long long)dt_us);
    printf("No-Filter RMS: %.2f (aliasing kept) -> FIR+Decim RMS: %.2f (7 MHz removed)\n",
           rms_bad, rms_good);
}

#ifdef ESP_PLATFORM
void app_main(void) { run_week06(); }
#else
int main(void) { run_week06(); return 0; }
#endif
