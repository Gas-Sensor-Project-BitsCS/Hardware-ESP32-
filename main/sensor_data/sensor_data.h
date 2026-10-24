#pragma once

#include <stdbool.h>

typedef struct {
    float smoke_ppm;
    float temperature_c;
    float humidity_pct;
    bool  alert_active;
    int   flame_p2p_mv;
} reading_t;

void sensor_data_init(void);

void sensor_data_set_gas(float smoke_ppm, bool alert_active);
void sensor_data_set_dht(float temperature_c, float humidity_pct);
void sensor_data_set_flame(int flame_p2p_mv);

void sensor_data_get(reading_t *out);
