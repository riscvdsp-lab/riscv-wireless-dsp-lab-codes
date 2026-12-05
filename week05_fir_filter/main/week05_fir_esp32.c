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

#define N_SAMPLES   1024
#define NUM_TAPS    15
#define FS_MHZ      40.0f

static const float FIR_COEFFS[NUM_TAPS] = {
    0.000000f, 0.004037f, 0.017045f, 0.041145f, 0.075030f,
    0.112611f, 0.144517f, 0.161230f, 0.144517f, 0.112611f,
    0.075030f, 0.041145f, 0.017045f, 0.004037f, 0.000000f
};

static float in_i[N_SAMPLES], in_q[N_SAMPLES];
static float out_i[N_SAMPLES], out_q[N_SAMPLES];

static void apply_complex_fir(const float *xi, const float *xq,
                              float *yi, float *yq, int n) {
    for (int i = 0; i < n; i++) {
        float acc_i = 0.0f, acc_q = 0.0f;
        for (int k = 0; k < NUM_TAPS; k++) {
            int idx = i - k;
            if (idx >= 0) {
                acc_i += xi[idx] * FIR_COEFFS[k];
                acc_q += xq[idx] * FIR_COEFFS[k];
            }
        }
        yi[i] = acc_i;
        yq[i] = acc_q;
    }
}

static void run_week05(void) {
    float pwr_in = 0.0f, pwr_out = 0.0f;
    for (int n = 0; n < N_SAMPLES; n++) {
        float t = (float)n / FS_MHZ;
        in_i[n] = 100.0f * cosf(2.0f * M_PI * 1.5f * t) + 80.0f * cosf(2.0f * M_PI * 7.0f * t);
        in_q[n] = 100.0f * sinf(2.0f * M_PI * 1.5f * t) + 80.0f * sinf(2.0f * M_PI * 7.0f * t);
        pwr_in += in_i[n] * in_i[n] + in_q[n] * in_q[n];
    }
    int64_t t0 = esp_timer_get_time();
    apply_complex_fir(in_i, in_q, out_i, out_q, N_SAMPLES);
    int64_t dt_us = esp_timer_get_time() - t0;

    for (int n = NUM_TAPS; n < N_SAMPLES; n++) {
        pwr_out += out_i[n] * out_i[n] + out_q[n] * out_q[n];
    }
    printf("=== ESP32-S31 15-tap FIR Filter ===\n");
    printf("Samples: %d | Elapsed: %lld us\n", N_SAMPLES, (long long)dt_us);
    printf("RMS before: %.2f -> RMS after: %.2f\n",
           sqrtf(pwr_in / N_SAMPLES), sqrtf(pwr_out / (N_SAMPLES - NUM_TAPS)));
}

#ifdef ESP_PLATFORM
void app_main(void) { run_week05(); }
#else
int main(void) { run_week05(); return 0; }
#endif