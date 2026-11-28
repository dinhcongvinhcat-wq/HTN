#include <stdio.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/semphr.h>
#include <driver/gpio.h>
#include <driver/adc.h>
#include <driver/ledc.h>
#include <driver/i2c.h>
#include <esp_log.h>
#include <esp_system.h>
#include <soc/rtc_cntl_reg.h>
#include "ssd1306.h"
#include "onewire_bus.h"
#include "ds18b20.h"
#include <esp_rmaker_core.h>
#include <esp_rmaker_standard_types.h>
#include <esp_rmaker_standard_params.h>
#include "app_priv.h"

static const char *TAG = "app_driver";

#define TEMP_ERROR  (-99.0f)

/* ===== Biến toàn cục ===== */
bool water_sensor_enable = true;   /* bật/tắt tự động theo cảm biến */
bool g_power_state       = false;  /* true = đang điều khiển bằng app */

static volatile float g_temperature     = TEMP_ERROR;
static volatile float g_ph_value        = DEFAULT_PH;
static volatile float g_turbidity_value = DEFAULT_NTU;

static SemaphoreHandle_t       s_relay_mutex = NULL;  /* bảo vệ bơm/xả + g_power_state */
static ssd1306_handle_t        ssd1306_dev   = NULL;
static onewire_bus_handle_t    ow_bus        = NULL;
static ds18b20_device_handle_t ds18b20       = NULL;

/* ===== Báo RainMaker (an toàn khi thiết bị/param chưa được tạo) ===== */
static void report_power(esp_rmaker_device_t *dev, bool on)
{
    if (!dev) return;
    esp_rmaker_param_t *p = esp_rmaker_device_get_param_by_name(dev, ESP_RMAKER_DEF_POWER_NAME);
    if (p) esp_rmaker_param_update_and_report(p, esp_rmaker_bool(on));
}

static void report_float(esp_rmaker_device_t *dev, const char *param_name, float val)
{
    if (!dev) return;
    esp_rmaker_param_t *p = esp_rmaker_device_get_param_by_name(dev, param_name);
    if (p) esp_rmaker_param_update_and_report(p, esp_rmaker_float(val));
}

static void report_temperature(float val)
{
    if (!temp_sensor_device) return;
    esp_rmaker_param_t *p = esp_rmaker_device_get_param_by_type(
        temp_sensor_device, ESP_RMAKER_PARAM_TEMPERATURE);
    if (p) esp_rmaker_param_update_and_report(p, esp_rmaker_float(val));
}

/* ===== GPIO / bơm / xả ===== */
void control_gpio(int gpio, bool state)
{
    gpio_set_level(gpio, state ? 1 : 0);
    ESP_LOGI(TAG, "GPIO %d -> %s", gpio, state ? "ON" : "OFF");
}

/* Đặt trạng thái bơm/xả (gọi khi đang giữ s_relay_mutex).
 * Luôn tắt cái kia trước, chờ 200ms rồi mới bật. */
static void set_pump_drain(bool pump, bool drain)
{
    if (pump) {
        control_gpio(DRAIN_GPIO, false);
        vTaskDelay(pdMS_TO_TICKS(200));
        control_gpio(PUMP_GPIO, true);
    } else {
        control_gpio(PUMP_GPIO, false);
        vTaskDelay(pdMS_TO_TICKS(200));
        control_gpio(DRAIN_GPIO, drain);
    }
    report_power(pump_device, pump);
    report_power(drain_device, drain);
}

/* ===== ADC ===== */
static float read_adc_voltage(int channel, int samples, int delay_ms)
{
    float sum = 0;
    for (int i = 0; i < samples; i++) {
        sum += adc1_get_raw(channel);
        vTaskDelay(pdMS_TO_TICKS(delay_ms));
    }
    return (sum / samples) * 3.3f / 4095.0f;
}

static float read_ph_sensor(void)
{
    float voltage = read_adc_voltage(PH_SENSOR_GPIO, 20, 10);
    return 7.0f + (2.5f - voltage) / 0.18f;
}

static float read_turbidity_sensor(void)
{
    float voltage = read_adc_voltage(TURBIDITY_SENSOR_GPIO, 50, 2);
    float ntu = (2.6f - voltage) * 1500;       /* 2.6V = nước sạch */
    if (ntu < 0)    ntu = 0;
    if (ntu > 3000) ntu = 3000;
    return ntu;
}

/* XKC-Y26-V (PNP): mức cao = nước đầy */
static bool is_water_level_high(void)
{
    return gpio_get_level(WATER_LEVEL_GPIO) == 1;
}

/* ===== DS18B20 ===== */
static esp_err_t ds18b20_sensor_init(void)
{
    onewire_bus_config_t     bus_cfg = { .bus_gpio_num = DS18B20_GPIO };
    onewire_bus_rmt_config_t rmt_cfg = { .max_rx_bytes = 10 };
    ds18b20_config_t         ds_cfg  = {};

    esp_err_t err = onewire_new_bus_rmt(&bus_cfg, &rmt_cfg, &ow_bus);
    if (err != ESP_OK) return err;

    err = ds18b20_new_device_from_bus(ow_bus, &ds_cfg, &ds18b20);
    if (err != ESP_OK) {
        ds18b20 = NULL;
        return err;
    }
    return ds18b20_set_resolution(ds18b20, DS18B20_RESOLUTION_12B);
}

static float read_temperature(void)
{
    float temp = 0;
    if (ds18b20 == NULL) return TEMP_ERROR;

    if (ds18b20_trigger_temperature_conversion(ds18b20) != ESP_OK) return TEMP_ERROR;
    vTaskDelay(pdMS_TO_TICKS(800));            /* 12-bit cần ~750ms để chuyển đổi */
    if (ds18b20_get_temperature(ds18b20, &temp) != ESP_OK) return TEMP_ERROR;
    return temp;
}

/* ===== OLED ===== */
static void i2c_master_init_internal(void)
{
    i2c_config_t conf = {
        .mode             = I2C_MODE_MASTER,
        .sda_io_num       = (gpio_num_t)I2C_MASTER_SDA_IO,
        .sda_pullup_en    = GPIO_PULLUP_ENABLE,
        .scl_io_num       = (gpio_num_t)I2C_MASTER_SCL_IO,
        .scl_pullup_en    = GPIO_PULLUP_ENABLE,
        .master.clk_speed = I2C_MASTER_FREQ_HZ,
        .clk_flags        = I2C_SCLK_SRC_FLAG_FOR_NOMAL,
    };
    ESP_ERROR_CHECK(i2c_param_config(I2C_MASTER_NUM, &conf));
    ESP_ERROR_CHECK(i2c_driver_install(I2C_MASTER_NUM, conf.mode, 0, 0, 0));
}

void i2c_master_init(void)
{
    i2c_master_init_internal();
}

/* Chỉ được gọi từ sensor_task (1 task duy nhất) nên không cần khóa I2C */
void display_sensor_data(void)
{
    if (ssd1306_dev == NULL) return;

    char buf[32];
    ssd1306_clear_screen(ssd1306_dev, 0x00);

    if (g_temperature == TEMP_ERROR) {
        snprintf(buf, sizeof(buf), "Temp: ERR");
    } else {
        snprintf(buf, sizeof(buf), "Temp: %.1fC", g_temperature);
    }
    ssd1306_draw_string(ssd1306_dev, 0, 0, (const uint8_t *)buf, 16, 1);

    snprintf(buf, sizeof(buf), "pH: %.2f", g_ph_value);
    ssd1306_draw_string(ssd1306_dev, 0, 16, (const uint8_t *)buf, 16, 1);

    snprintf(buf, sizeof(buf), "Turb: %.0fNTU", g_turbidity_value);
    ssd1306_draw_string(ssd1306_dev, 0, 32, (const uint8_t *)buf, 16, 1);

    snprintf(buf, sizeof(buf), "Water: %s", is_water_level_high() ? "DAY!" : "THAP");
    ssd1306_draw_string(ssd1306_dev, 0, 48, (const uint8_t *)buf, 16, 1);

    ssd1306_refresh_gram(ssd1306_dev);
}

/* ===== Servo ===== */
void servo_set_angle(int angle)
{
    if (angle < 0)   angle = 0;
    if (angle > 180) angle = 180;

    int      us   = 500 + angle * 2000 / 180;   /* 0.5ms .. 2.5ms */
    uint32_t duty = (us * 8191) / 20000;        /* 13 bit, chu kỳ 20ms */
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, duty);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
}

static void servo_init(void)
{
    ledc_timer_config_t timer = {
        .speed_mode      = LEDC_LOW_SPEED_MODE,
        .timer_num       = LEDC_TIMER_0,
        .duty_resolution = LEDC_TIMER_13_BIT,
        .freq_hz         = 50,
        .clk_cfg         = LEDC_AUTO_CLK,
    };
    ledc_timer_config(&timer);

    ledc_channel_config_t channel = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel    = LEDC_CHANNEL_0,
        .timer_sel  = LEDC_TIMER_0,
        .intr_type  = LEDC_INTR_DISABLE,
        .gpio_num   = SERVO_GPIO,
        .duty       = 0,
        .hpoint     = 0,
    };
    ledc_channel_config(&channel);
    servo_set_angle(90);
}

/* ===== Điều khiển tự động ===== */
void check_sensor_and_control(void)
{
    static bool alert_sent = false;   /* chỉ cảnh báo 1 lần mỗi đợt xả */

    if (!water_sensor_enable) return;

    xSemaphoreTake(s_relay_mutex, portMAX_DELAY);

    /* Kiểm tra lại trong khóa: app có thể vừa chuyển sang chế độ thủ công */
    if (g_power_state) {
        xSemaphoreGive(s_relay_mutex);
        return;
    }

    bool full  = is_water_level_high();
    bool dirty = g_turbidity_value > TURBIDITY_THRESHOLD_NTU;

    if (!full) {
        ESP_LOGI(TAG, "Nuoc THAP -> bom ON");
        set_pump_drain(true, false);
        alert_sent = false;
    } else if (!dirty) {
        ESP_LOGI(TAG, "Nuoc DAY + SACH -> tat het");
        set_pump_drain(false, false);
        alert_sent = false;
    } else {
        ESP_LOGW(TAG, "Nuoc DAY + BAN (%.0f NTU) -> xa ON", g_turbidity_value);
        set_pump_drain(false, true);
        if (!alert_sent) {
            esp_rmaker_raise_alert("Water DIRTY - draining");
            alert_sent = true;
        }
    }

    xSemaphoreGive(s_relay_mutex);
}

/* ===== Task cảm biến duy nhất: đọc -> báo app -> điều khiển -> hiển thị ===== */
static void sensor_task(void *arg)
{
    while (1) {
        g_temperature     = read_temperature();
        g_ph_value        = read_ph_sensor();
        g_turbidity_value = read_turbidity_sensor();

        if (g_temperature != TEMP_ERROR) {
            report_temperature(g_temperature);
        }
        report_float(ph_sensor_device,        RMAKER_PARAM_PH,        g_ph_value);
        report_float(turbidity_sensor_device, RMAKER_PARAM_TURBIDITY, g_turbidity_value);

        if (!g_power_state) {
            check_sensor_and_control();
        }

        display_sensor_data();

        ESP_LOGI(TAG, "Temp=%.2fC | pH=%.2f | Turb=%.0fNTU | Water=%s | Mode=%s",
                 g_temperature, g_ph_value, g_turbidity_value,
                 is_water_level_high() ? "DAY" : "THAP",
                 g_power_state ? "APP" : "AUTO");

        vTaskDelay(pdMS_TO_TICKS(SENSOR_UPDATE_PERIOD));
    }
}

/* ===== Getter ===== */
float app_get_current_temperature(void) { return g_temperature; }
float app_get_current_ph(void)          { return g_ph_value; }
float app_get_current_turbidity(void)   { return g_turbidity_value; }

/* ===== Khởi tạo ===== */
esp_err_t app_sensor_init(void)
{
    adc1_config_width(ADC_WIDTH_BIT_12);
    adc1_config_channel_atten(PH_SENSOR_GPIO,        ADC_ATTEN_DB_12);
    adc1_config_channel_atten(TURBIDITY_SENSOR_GPIO, ADC_ATTEN_DB_12);

    gpio_config_t water_conf = {
        .pin_bit_mask = 1ULL << WATER_LEVEL_GPIO,
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_ENABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    gpio_config(&water_conf);

    if (xTaskCreate(sensor_task, "sensor_task", 6144, NULL, 5, NULL) != pdPASS) {
        ESP_LOGE(TAG, "Tao sensor_task that bai");
        return ESP_FAIL;
    }
    return ESP_OK;
}

void app_driver_init(void)
{
    /* Tắt brownout detector (nên kiểm tra lại nguồn cấp thay vì tắt) */
    WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);

    s_relay_mutex = xSemaphoreCreateMutex();
    if (s_relay_mutex == NULL) {
        ESP_LOGE(TAG, "Tao mutex that bai");
        esp_restart();
    }

    /* OLED */
    i2c_master_init_internal();
    ssd1306_dev = ssd1306_create(I2C_MASTER_NUM, SSD1306_I2C_ADDRESS);
    if (ssd1306_dev) {
        ssd1306_clear_screen(ssd1306_dev, 0x00);
        ssd1306_refresh_gram(ssd1306_dev);
    } else {
        ESP_LOGE(TAG, "Khong khoi tao duoc OLED");
    }

    /* GPIO output: servo, xả, bơm (mặc định tắt) */
    gpio_config_t out_conf = {
        .mode         = GPIO_MODE_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
        .pin_bit_mask = (1ULL << SERVO_GPIO) | (1ULL << DRAIN_GPIO) | (1ULL << PUMP_GPIO),
    };
    gpio_config(&out_conf);
    gpio_set_level(DRAIN_GPIO, 0);
    gpio_set_level(PUMP_GPIO, 0);
    servo_init();

    /* DS18B20 (nếu lỗi vẫn chạy tiếp, nhiệt độ hiển thị ERR) */
    if (ds18b20_sensor_init() != ESP_OK) {
        ESP_LOGE(TAG, "DS18B20 loi, bo qua nhiet do");
    }

    /* pH, độ đục, mực nước + task đọc cảm biến */
    if (app_sensor_init() != ESP_OK) {
        ESP_LOGE(TAG, "Khoi tao cam bien that bai");
    }
}

/* ===== API công khai (gọi từ app RainMaker) ===== */
int app_driver_set_state(bool state)
{
    xSemaphoreTake(s_relay_mutex, portMAX_DELAY);
    g_power_state = true;   /* chuyển sang chế độ điều khiển bằng app */
    set_pump_drain(state, false);
    xSemaphoreGive(s_relay_mutex);
    return ESP_OK;
}

int app_driver_set_servo(bool state)
{
    servo_set_angle(state ? 180 : 90);
    return ESP_OK;
}
