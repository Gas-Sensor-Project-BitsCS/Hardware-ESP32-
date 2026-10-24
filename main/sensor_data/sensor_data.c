#include "sensor_data.h"

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

static reading_t s_data;
static SemaphoreHandle_t s_mutex = NULL;

void sensor_data_init(void){
    s_mutex = xSemaphoreCreateMutex();
}

void sensor_data_set_gas(float smoke_ppm, bool alert_active){
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    s_data.smoke_ppm = smoke_ppm;
    s_data.alert_active = alert_active;
    xSemaphoreGive(s_mutex);
}

void sensor_data_set_dht(float temperature_c, float humidity_pct){
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    s_data.temperature_c = temperature_c;
    s_data.humidity_pct = humidity_pct;
    xSemaphoreGive(s_mutex);
}

void sensor_data_set_flame(int flame_p2p_mv){
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    s_data.flame_p2p_mv = flame_p2p_mv;
    xSemaphoreGive(s_mutex);
}

void sensor_data_get(reading_t *out){
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    *out = s_data;
    xSemaphoreGive(s_mutex);
}
