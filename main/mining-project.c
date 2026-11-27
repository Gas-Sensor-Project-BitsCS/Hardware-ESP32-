#include <stdio.h>
#include <math.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "driver/gpio.h"
#include <stdbool.h>
#include "nvs_flash.h"
#include "nvs.h"
#include "esp_heap_caps.h"
#include "driver/i2c_master.h"

#include "wifi_connect.h"
#include "http_client.h"
#include "dht11.h"
#include "lcd.h"
#include "sensor_data.h"

static const char *TAG = "MQ2";

/* -------------------- Configuration -------------------- */
//GPIO34 = ADC1_CHANNEL_6
#define MQ2_ADC_UNIT        ADC_UNIT_1
#define MQ2_ADC_CHANNEL     ADC_CHANNEL_6
#define MQ2_ADC_ATTEN       ADC_ATTEN_DB_12     //0-3.3V full range

// We built a 10k/10k voltage divider so GPIO34 only sees half of the
// MQ-2's actual AOUT voltage. Multiply readings by this to reconstruct
// the real AOUT value.
#define DIVIDER_FACTOR          2.0f
#define VCC                     5.0f    // Sensor is powered at 5V
#define RL_VALUE_KOHM           5.0f    //Sensors on board load resistor (assume 5k ohm)

#define RO_CLEAN_AIR_FACTOR     9.83f   //MQ-2 datasheet clean air factor Rs/Ro ration

#define WARMUP_MS               60000   //Warmup the sensor once at start to let the sensor become stable (reduced to 6s for quick testing)
#define CALIBRATION_SAMPLES     50      //Number of times to check reading and avg it in clean air for a baseline

// Power-law regression constants per gas: ppm = a * (Rs/Ro)^b
// Source: MQ-2 datasheet log-log curve fits (MQSensorsLib constants).
// No distinct "Smoke" curve is commonly published for MQ-2 - it's
// approximated here with the LPG curve, since the two lines sit close
// together on the datasheet graph. Treat as an estimate, not exact.
#define SMOKE_A                 574.25f
#define SMOKE_B                 -2.222f

// Dummy placeholders until the temperature/humidity sensor is wired up.
#define DUMMY_TEMPERATURE_C      30.0f
#define DUMMY_HUMIDITY_PCT       60.0f

// Flame Sensor
#define FLAME_ADC_CHANNEL   ADC_CHANNEL_4   // GPIO32

/* -------------------- Alert config (Phase 2, hardcoded) -------------------- */
#define LED_GPIO                 GPIO_NUM_25
#define BUZZER_GPIO              GPIO_NUM_26

#define GAS_THRESHOLD_PPM_ON      250.0f   // trigger alert above this
#define GAS_THRESHOLD_PPM_OFF     200.0f   // clear alert below this (hysteresis)


/* -------------------- NVS Storage Button -------------------- */
#define BOOT_BTN_GPIO            GPIO_NUM_18
#define BOOT_BTN_WINDOW_MS       (CONFIG_MQ2_RO_BUTTON_WINDOW_S * 1000)
#define BTN_POLL_MS              10
#define BTN_DEBOUNCE_SAMPLES     5

/* -------------------- Task config -------------------- */
// Application tasks run on core 1; Wi-Fi and lwIP run on core 0 by default,
// so this keeps network activity away from the timing-sensitive DHT11 read.
#define APP_CORE                 1

#define SENSOR_TASK_PRIO         5
#define HTTP_TASK_PRIO           3
#define DHT_TASK_PRIO            4
#define FLAME_TASK_PRIO          2
#define DISPLAY_TASK_PRIO        2

#define SENSOR_TASK_STACK        4096
#define HTTP_TASK_STACK          8192
#define DHT_TASK_STACK           3072
#define FLAME_TASK_STACK         3072
#define DISPLAY_TASK_STACK       3072

#define SENSOR_PERIOD_MS         500
#define SENSOR_LOG_EVERY_N       4       // log every 4th reading (~2 s)
#define DHT_PERIOD_MS            2000
#define HTTP_PERIOD_MS           2000
#define FLAME_PERIOD_MS          2000
#define DISPLAY_PERIOD_MS        500


/* -------------------- NVS Config (Ro persistence, Phase 3) -------------------- */
#define NVS_NAMESPACE   "mq2_cal"
#define NVS_KEY_RO      "ro_value"

static esp_err_t load_ro_from_nvs(float *ro_out){
    nvs_handle_t handle;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READONLY, &handle);
    if (err != ESP_OK) {
        return err;   // ESP_ERR_NVS_NOT_FOUND on first-ever boot, that's expected
    }

    size_t size = sizeof(float);
    err = nvs_get_blob(handle, NVS_KEY_RO, ro_out, &size);
    nvs_close(handle);
    return err;
}

static esp_err_t save_ro_to_nvs(float ro_in){
    nvs_handle_t handle;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        return err;
    }

    err = nvs_set_blob(handle, NVS_KEY_RO, &ro_in, sizeof(float));
    if (err == ESP_OK) {
        err = nvs_commit(handle);
    }
    nvs_close(handle);
    return err;
}


/* -------------------- Globals -------------------- */
static adc_oneshot_unit_handle_t adc_handle;
static adc_cali_handle_t cali_handle = NULL;
static bool have_calibration = false;
static float Ro = 10.0f; //Overwritten by calibrate_ro()

static bool alert_active = false;

static i2c_master_bus_handle_t i2c_bus;

static void update_alert(float smoke_ppm){
    if (!alert_active && smoke_ppm >= GAS_THRESHOLD_PPM_ON) {
        alert_active = true;
        ESP_LOGW(TAG, "ALERT: smoke_ppm=%.1f crossed ON threshold (%.1f)", smoke_ppm, GAS_THRESHOLD_PPM_ON);
    } else if (alert_active && smoke_ppm <= GAS_THRESHOLD_PPM_OFF) {
        alert_active = false;
        ESP_LOGI(TAG, "Alert cleared: smoke_ppm=%.1f dropped below OFF threshold (%.1f)", smoke_ppm, GAS_THRESHOLD_PPM_OFF);
    }
    // else: stay in whatever state we were already in (this is the hysteresis band)

    gpio_set_level(LED_GPIO, alert_active ? 1 : 0);
    gpio_set_level(BUZZER_GPIO, alert_active ? 1 : 0);
}

/* -------------------- ADC Setup -------------------- */
static void adc_init(void){

    // Creating ADC Unit Handle
    adc_oneshot_unit_init_cfg_t init_cfg = {
        .unit_id = MQ2_ADC_UNIT
    };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&init_cfg, &adc_handle));

    // Configure the specific channel we are reading
    adc_oneshot_chan_cfg_t chan_cfg = {
        .atten = MQ2_ADC_ATTEN,
        .bitwidth = ADC_BITWIDTH_DEFAULT
    };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc_handle, MQ2_ADC_CHANNEL, &chan_cfg));

    // Set up calibration so raw counts convert to accurate millivolts,
    // correcting for this specific chip's factory-measured characteristics.
    adc_cali_line_fitting_config_t cali_cfg = {
        .unit_id = MQ2_ADC_UNIT,
        .atten = MQ2_ADC_ATTEN,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };

    have_calibration = (adc_cali_create_scheme_line_fitting(&cali_cfg, &cali_handle) == ESP_OK);

    if (!have_calibration){
        // Falls back to simple linear math further down if this chip/IDF
        // combo doesn't support the calibration scheme.
        ESP_LOGW(TAG, "ADC Calibration scheme unavailable, using raw linear math");
    }

    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc_handle, FLAME_ADC_CHANNEL, &chan_cfg));
}

/* -------------------- I2C and LCD setup -------------------- */

static void i2c_bus_init(void){
    i2c_master_bus_config_t cfg = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = GPIO_NUM_21,
        .scl_io_num = GPIO_NUM_22,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    ESP_ERROR_CHECK(i2c_new_master_bus(&cfg, &i2c_bus));
}

// Pads to 16 chars so old text is overwritten without a flickery LCD_Clear()
static void lcd_line(uint8_t row, const char *text){
    char buf[LCD_COLS + 1];
    snprintf(buf, sizeof(buf), "%-*s", LCD_COLS, text);
    LCD_SetCursor(row, 0);
    LCD_Print(buf);
}

/* -------------------- Reading + math-------------------- */
// Returns the ACTUAL AOUT voltage at the sensor, after undoing the voltage divider.
static float read_aout_voltage(void){
    int raw = 0;
    ESP_ERROR_CHECK(adc_oneshot_read(adc_handle, MQ2_ADC_CHANNEL, &raw));

    int mv_at_gpio = 0;

    if(have_calibration){
        ESP_ERROR_CHECK(adc_cali_raw_to_voltage(cali_handle, raw, &mv_at_gpio));
    }else{
        mv_at_gpio = (int)((raw / 4095.0f) * 3300.0f);
    }

    float v_at_gpio = mv_at_gpio / 1000.0f; //Voltage at GPIO34
    float v_aout = v_at_gpio * DIVIDER_FACTOR; //real AOUT, before the divider voltage

    return v_aout;
}

//Rs = ((VCC - Vout) / Vout) * RL
static float compute_rs(float v_out){
    if(v_out <= 0.01f) v_out = 0.01f; // guard agaisnt divide by zero
    return ((VCC - v_out) / v_out) * RL_VALUE_KOHM;
}

//Generic power-law converter, reused for every gas: ppm = a * ratio^b
static float compute_ppm(float ratio, float a, float b){
    if(ratio <= 0.0f) ratio = 0.01f;
    return a * powf(ratio, b);
}

static void calibrate_ro(void){
    ESP_LOGI(TAG, "Calibrating Ro in clean air (%d samples)", CALIBRATION_SAMPLES);
    float rs_sum = 0.0f;

    for(int i = 0; i < CALIBRATION_SAMPLES; i++){
        rs_sum += compute_rs(read_aout_voltage());
        vTaskDelay(pdMS_TO_TICKS(100));
    }

    float rs_avg = rs_sum / CALIBRATION_SAMPLES;
    Ro = rs_avg / RO_CLEAN_AIR_FACTOR;
    ESP_LOGI(TAG, "Calibration done. Ro = %.2f kOhm", Ro);
}

/* -------------------- FLAME Sensor Readings -------------------- */
static int read_flame_mv(void){
    int raw = 0, mv = 0;
    ESP_ERROR_CHECK(adc_oneshot_read(adc_handle, FLAME_ADC_CHANNEL, &raw));
    if (have_calibration) {
        ESP_ERROR_CHECK(adc_cali_raw_to_voltage(cali_handle, raw, &mv));
    } else {
        mv = (int)((raw / 4095.0f) * 3300.0f);
    }
    return mv;
}

/* -------------------- RAM Usage -------------------- */
static void print_memory_usage(void){
    size_t free_heap     = esp_get_free_heap_size();
    size_t min_free_heap  = esp_get_minimum_free_heap_size();
    size_t total_heap    = heap_caps_get_total_size(MALLOC_CAP_DEFAULT);
    size_t used_heap     = total_heap - free_heap;

    ESP_LOGI(TAG, "---- RAM usage ----");
    ESP_LOGI(TAG, "Total heap:          %u bytes (%.1f KB)", (unsigned)total_heap, total_heap / 1024.0f);
    ESP_LOGI(TAG, "Used heap (now):     %u bytes (%.1f KB)", (unsigned)used_heap, used_heap / 1024.0f);
    ESP_LOGI(TAG, "Free heap (now):     %u bytes (%.1f KB)", (unsigned)free_heap, free_heap / 1024.0f);
    ESP_LOGI(TAG, "Min free heap ever:  %u bytes (%.1f KB)", (unsigned)min_free_heap, min_free_heap / 1024.0f);
}

/* -------------------- GPIO(Buzzer + LED) Setup -------------------- */

static void alert_gpio_init(void){
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << LED_GPIO) | (1ULL << BUZZER_GPIO),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&io_conf));

    // Start in a known "off" state
    gpio_set_level(LED_GPIO, 0);
    gpio_set_level(BUZZER_GPIO, 0);
}

/* -------------------- NVS Storage Button Setup -------------------- */

static void boot_button_init(void){
    gpio_config_t io_conf = {
        .pin_bit_mask = 1ULL << BOOT_BTN_GPIO,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&io_conf));
}

static bool wait_for_button_press(uint32_t timeout_ms){
    TickType_t start = xTaskGetTickCount();
    int stable = 0;
    int last_shown = -1;

    while(1){
        uint32_t elapsed_ms = (xTaskGetTickCount() - start) * portTICK_PERIOD_MS;
        if(elapsed_ms >= timeout_ms) return false;

        if(gpio_get_level(BOOT_BTN_GPIO) == 0){
            if(++stable >= BTN_DEBOUNCE_SAMPLES) return true;
        }else{
            stable = 0;
        }

        int remaining_s = (timeout_ms - elapsed_ms + 999) / 1000;
        if(remaining_s != last_shown){
            last_shown = remaining_s;
            char l1[32];
            snprintf(l1, sizeof(l1), "Press btn: %2ds", remaining_s);
            lcd_line(0, "Use saved Ro?");
            lcd_line(1, l1);
        }

        vTaskDelay(pdMS_TO_TICKS(BTN_POLL_MS));
    }
}

/* -------------------- Tasks -------------------- */

// Safety path: reads the gas sensor and drives the LED/buzzer directly.
// Nothing in this task may block on network, LCD or DHT11.
static void sensor_task(void *arg){
    TickType_t last_wake = xTaskGetTickCount();
    int log_count = 0;

    while(1){
        float v_aout = read_aout_voltage();
        float rs = compute_rs(v_aout);
        float ratio = rs / Ro;
        float smoke_ppm = compute_ppm(ratio, SMOKE_A, SMOKE_B);

        update_alert(smoke_ppm);
        sensor_data_set_gas(smoke_ppm, alert_active);

        if(++log_count >= SENSOR_LOG_EVERY_N){
            log_count = 0;
            ESP_LOGI(TAG, "AOUT:%.3fV Rs:%.2fk Ro:%.2fk Rs/Ro:%.2f | Smoke:%.1f ppm",
                     v_aout, rs, Ro, ratio, smoke_ppm);
        }

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(SENSOR_PERIOD_MS));
    }
}

static void dht_task(void *arg){
    float last_temp = 0.0f;
    float last_humidity = 0.0f;

    while(1){
        DHT11_Data_t dht_data;
        DHT11_Status_t dht_status = DHT11_ReadData(&dht_data);

        if (dht_status != DHT11_OK) {
            ESP_LOGW(TAG, "DHT11 read failed (status=%d), retrying once", dht_status);
            vTaskDelay(pdMS_TO_TICKS(50));   // brief pause lets the line settle before retry
            dht_status = DHT11_ReadData(&dht_data);
        }

        if (dht_status == DHT11_OK) {
            last_temp = (float)dht_data.temperature;
            last_humidity = (float)dht_data.humidity;
        } else {
            ESP_LOGW(TAG, "DHT11 read failed (status=%d), keeping last known values", dht_status);
        }

        sensor_data_set_dht(last_temp, last_humidity);
        vTaskDelay(pdMS_TO_TICKS(DHT_PERIOD_MS));
    }
}

static void flame_task(void *arg){
    while(1){
        int fmin = 3300, fmax = 0;

        for (int i = 0; i < 64; i++) {
            int mv = read_flame_mv();
            if (mv < fmin) fmin = mv;
            if (mv > fmax) fmax = mv;
            vTaskDelay(pdMS_TO_TICKS(10));   // ~100 Hz sampling
        }

        ESP_LOGI(TAG, "Flame: min=%d max=%d p2p=%d mV", fmin, fmax, fmax - fmin);
        sensor_data_set_flame(fmax - fmin);

        vTaskDelay(pdMS_TO_TICKS(FLAME_PERIOD_MS));
    }
}

static void http_task(void *arg){
    while(1){
        reading_t r;
        sensor_data_get(&r);

        esp_err_t send_err = send_sensor_reading(r.smoke_ppm, r.temperature_c, r.humidity_pct);
        if (send_err != ESP_OK) {
            ESP_LOGW(TAG, "Failed to send reading to server");
        }

        vTaskDelay(pdMS_TO_TICKS(HTTP_PERIOD_MS));
    }
}

// Only task that talks to the LCD once the system is running.
static void display_task(void *arg){
    while(1){
        reading_t r;
        sensor_data_get(&r);

        char l0[17], l1[17];
        snprintf(l0, sizeof(l0), "Smoke:%7.1fppm", r.smoke_ppm);
        snprintf(l1, sizeof(l1), "T:%2.0fC H:%2.0f%% %-4s", r.temperature_c, r.humidity_pct,
                 r.alert_active ? "ALRT" : "OK");
        lcd_line(0, l0);
        lcd_line(1, l1);

        vTaskDelay(pdMS_TO_TICKS(DISPLAY_PERIOD_MS));
    }
}

/* -------------------- Main -------------------- */

void app_main(void)
{
    adc_init();
    alert_gpio_init();
    DHT11_Init();
    i2c_bus_init();
    
    //LCD Display
    bool lcd_ok = (LCD_Init(i2c_bus) == LCD_OK);
    if (lcd_ok) {
        lcd_line(0, "IOTronics Gas");
        lcd_line(1, "Starting...");
    } else {
        ESP_LOGW(TAG, "LCD not found, continuing without display");
    }

    for (int i = 0; i < 3; i++) {
        LCD_Backlight(0);
        vTaskDelay(pdMS_TO_TICKS(400));
        LCD_Backlight(1);
        vTaskDelay(pdMS_TO_TICKS(400));
    }

    boot_button_init();
    bool use_saved_ro = wait_for_button_press(BOOT_BTN_WINDOW_MS);
    if(use_saved_ro){
        ESP_LOGI(TAG, "Button pressed: using saved Ro if available");
    }else{
        ESP_LOGI(TAG, "No button press: fresh calibration");
    }
    // ESP_LOGI(TAG, use_saved_ro ? "Button pressed: using saved Ro if available" : "No button press: fresh calibration");

    // Connect to Wi-Fi before we do anything that needs the network.
    // This blocks until connected (or gives up after a few retries).
    if (wifi_connect_init() != ESP_OK) {
        ESP_LOGE(TAG, "Wi-Fi connection failed, sensor readings will not be sent");
    }

    bool ro_loaded = false;

    if (use_saved_ro) {
        if (load_ro_from_nvs(&Ro) == ESP_OK && isfinite(Ro) && Ro > 0.0f) {
            ro_loaded = true;
            ESP_LOGI(TAG, "Loaded saved Ro = %.2f kOhm from NVS, skipping calibration", Ro);
        } else {
            ESP_LOGW(TAG, "No valid saved Ro in NVS, running fresh calibration instead");
        }
    }

    if (!ro_loaded) {
        ESP_LOGI(TAG, "Warming up (%d s)... keep sensor in clean air.", WARMUP_MS / 1000);
        lcd_line(0, "Warming up...");
        lcd_line(1, "Keep in clean air");
        vTaskDelay(pdMS_TO_TICKS(WARMUP_MS));
        calibrate_ro();
        save_ro_to_nvs(Ro);
    }

    print_memory_usage();

    // Ro is written only above this line. Once the tasks start, sensor_task
    // is the only reader, so Ro needs no lock until runtime recalibration exists.
    sensor_data_init();

    xTaskCreatePinnedToCore(sensor_task, "sensor", SENSOR_TASK_STACK, NULL, SENSOR_TASK_PRIO, NULL, APP_CORE);
    xTaskCreatePinnedToCore(dht_task,    "dht",    DHT_TASK_STACK,    NULL, DHT_TASK_PRIO,    NULL, APP_CORE);
    xTaskCreatePinnedToCore(flame_task,  "flame",  FLAME_TASK_STACK,  NULL, FLAME_TASK_PRIO,  NULL, APP_CORE);
    xTaskCreatePinnedToCore(http_task,   "http",   HTTP_TASK_STACK,   NULL, HTTP_TASK_PRIO,   NULL, APP_CORE);

    if (lcd_ok) {
        xTaskCreatePinnedToCore(display_task, "display", DISPLAY_TASK_STACK, NULL, DISPLAY_TASK_PRIO, NULL, APP_CORE);
    }
}