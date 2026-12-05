#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include <math.h>
#ifdef ESP_PLATFORM
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#endif

#define TX_AMPLITUDE 180.0f

static const float QPSK_I[4] = {  0.70710678f, -0.70710678f, -0.70710678f,  0.70710678f };
static const float QPSK_Q[4] = {  0.70710678f,  0.70710678f, -0.70710678f, -0.70710678f };
static const char *GRAY_STR[4] = { "00", "01", "11", "10" };

static inline uint8_t bits_to_gray_idx(int b1, int b0) {
    if (b1 == 0 && b0 == 0) return 0;
    if (b1 == 0 && b0 == 1) return 1;
    if (b1 == 1 && b0 == 1) return 2;
    return 3;
}

static inline int16_t clamp_s10(float val) {
    int32_t v = (int32_t)lrintf(val);
    return (v > 511) ? 511 : (v < -512 ? -512 : (int16_t)v);
}

static inline uint32_t pack_espsdr_word(int16_t i_s10, int16_t q_s10) {
    return (((uint32_t)(i_s10 & 0x3FF)) << 10) | ((uint32_t)(q_s10 & 0x3FF));
}

static inline void unpack_espsdr_word(uint32_t word, int16_t *i_out, int16_t *q_out) {
    int32_t ri = (int32_t)((word >> 10) & 0x3FF);
    int32_t rq = (int32_t)(word & 0x3FF);
    if (ri & 0x200) ri -= 1024;
    if (rq & 0x200) rq -= 1024;
    *i_out = (int16_t)ri;
    *q_out = (int16_t)rq;
}

static void run_week08(void) {
    const char *msg = "ESP32";
    int len = (int)strlen(msg), mismatch = 0, sym_count = 0;
    printf("=== WEEK08 QPSK Gray Coding & 32-bit Word Packing ===\n");
    for (int c = 0; c < len; c++) {
        uint8_t ch = (uint8_t)msg[c];
        for (int shift = 6; shift >= 0; shift -= 2) {
            uint8_t idx = bits_to_gray_idx((ch >> (shift + 1)) & 1, (ch >> shift) & 1);
            int16_t i_tx = clamp_s10(QPSK_I[idx] * TX_AMPLITUDE);
            int16_t q_tx = clamp_s10(QPSK_Q[idx] * TX_AMPLITUDE);
            uint32_t word = pack_espsdr_word(i_tx, q_tx);
            int16_t i_rx, q_rx;
            unpack_espsdr_word(word, &i_rx, &q_rx);
            if (i_rx != i_tx || q_rx != q_tx) mismatch++;
            if (sym_count < 8) {
                printf("Sym %02d | bits=%s -> I=%+4d, Q=%+4d | word=0x%08lX\n",
                       sym_count, GRAY_STR[idx], i_tx, q_tx, (unsigned long)word);
            }
            sym_count++;
        }
    }
    printf("Total symbols: %d (%d bits) | Pack mismatch: %d\n", sym_count, sym_count * 2, mismatch);
}

#ifdef ESP_PLATFORM
void app_main(void) { run_week08(); }
#else
int main(void) { run_week08(); return 0; }
#endif
