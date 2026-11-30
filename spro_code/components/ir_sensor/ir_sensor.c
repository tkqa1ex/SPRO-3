#include "ir_sensor.h"
#include <stdio.h>
#include "freertos/task.h"
#include "esp_rom_sys.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"

#define IR_ADC_ATTEN    ADC_ATTEN_DB_12
#define SAMPLES         5

static const int ADC_LEFT_IR   = ADC_CHANNEL_4;
static const int ADC_CENTER_IR = ADC_CHANNEL_5;
static const int ADC_RIGHT_IR  = ADC_CHANNEL_6;

static adc_oneshot_unit_handle_t adc_handle = NULL;
static adc_cali_handle_t cali_handle = NULL;

SemaphoreHandle_t READ_CENTER_IR_sem = NULL;

static int read_voltage_IR(const int current_adc_channel) {
    int raw_sum = 0;
    int raw_single = 0;

    for (int i = 0; i < SAMPLES; i++) {
        ESP_ERROR_CHECK(adc_oneshot_read(adc_handle, current_adc_channel, &raw_single));
        raw_sum += raw_single;
        esp_rom_delay_us(50);
    }

    int raw_avg = raw_sum / SAMPLES;
    int voltage_mv = 0;
    ESP_ERROR_CHECK(adc_cali_raw_to_voltage(cali_handle, raw_avg, &voltage_mv));

    printf("Raw: %d | Voltage: %d mV | Channel: %d\n", raw_avg, voltage_mv, current_adc_channel);
    return voltage_mv;
}

static void READ_IR(void *pvParameters) {
    while (1) {
        int voltage_LEFT  = read_voltage_IR(ADC_LEFT_IR);
        int voltage_RIGHT = read_voltage_IR(ADC_RIGHT_IR);
        (void)voltage_LEFT;   // Remove once you use these values
        (void)voltage_RIGHT;
        vTaskDelay(pdMS_TO_TICKS(200));
    }
}

static void READ_IR_CENTER(void *pvParameters) {
    while (1) {
        if (xSemaphoreTake(READ_CENTER_IR_sem, portMAX_DELAY) == pdTRUE) {
            int voltage_center = read_voltage_IR(ADC_CENTER_IR);
            (void)voltage_center; // Remove once you use this value
        }
    }
}

void init_analog(void) {
    adc_oneshot_unit_init_cfg_t unit_cfg = {
        .unit_id = ADC_UNIT_1,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };

    adc_oneshot_chan_cfg_t chan_cfg = {
        .bitwidth = ADC_BITWIDTH_DEFAULT,
        .atten = IR_ADC_ATTEN,
    };

    ESP_ERROR_CHECK(adc_oneshot_new_unit(&unit_cfg, &adc_handle));
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc_handle, ADC_RIGHT_IR,  &chan_cfg));
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc_handle, ADC_LEFT_IR,   &chan_cfg));
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc_handle, ADC_CENTER_IR, &chan_cfg));

    adc_cali_curve_fitting_config_t cali_cfg = {
        .unit_id = ADC_UNIT_1,
        .atten = IR_ADC_ATTEN,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    ESP_ERROR_CHECK(adc_cali_create_scheme_curve_fitting(&cali_cfg, &cali_handle));

    READ_CENTER_IR_sem = xSemaphoreCreateBinary();

    xTaskCreatePinnedToCore(READ_IR, "read_ir_lr", 4096, NULL, 5, NULL, tskNO_AFFINITY);
    xTaskCreatePinnedToCore(READ_IR_CENTER, "read_ir_center", 4096, NULL, 5, NULL, tskNO_AFFINITY);
}