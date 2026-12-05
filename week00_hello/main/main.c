#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_chip_info.h"

void app_main(void) {
    esp_chip_info_t chip_info;
    esp_chip_info(&chip_info);
    printf("Hello ESP32-S31 DSP Lab! Cores=%d, Rev=%d\n",
           chip_info.cores, chip_info.revision);
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(2000));
    }
}
