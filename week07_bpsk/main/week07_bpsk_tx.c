#include <stdio.h>
#include <stdint.h>
#include <string.h>
#ifdef ESP_PLATFORM
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#endif

#define SPS           8
#define TX_AMPLITUDE  180

static void run_week07(void) {
    const char *msg = "HI";
    int msg_len = (int)strlen(msg);
    printf("=== WEEK07 BPSK TX START (msg=%s, bits=%d, samples=%d) ===\n",
           msg, msg_len * 8, msg_len * 8 * SPS);
    printf("n,bit,I,Q\n");
    int n = 0;
    for (int c = 0; c < msg_len; c++) {
        uint8_t ch = (uint8_t)msg[c];
        for (int b = 7; b >= 0; b--) {
            int bit = (ch >> b) & 1;
            int16_t sym_i = bit ? TX_AMPLITUDE : -TX_AMPLITUDE;
            for (int k = 0; k < SPS; k++) {
                printf("%d,%d,%d,0\n", n++, bit, sym_i);
            }
        }
    }
    printf("=== WEEK07 BPSK TX END ===\n");
}

#ifdef ESP_PLATFORM
void app_main(void) { run_week07(); }
#else
int main(void) { run_week07(); return 0; }
#endif
