/*
 * Practical Task #2 - Question 1: Round-Robin Scheduling
 * Pump-Station Beacon Controller (Seeed Studio XIAO ESP32-C3)
 *
 * Pin Map (avoiding strapping pins GPIO2, GPIO8, GPIO9):
 *   LED1 (Red)    - D1 (GPIO3)
 *   LED2 (Green)  - D2 (GPIO4)
 *   LED3 (Yellow) - D3 (GPIO5)
 *   OLED SDA      - D4 (GPIO6)
 *   OLED SCL      - D5 (GPIO7)
 *
 * FreeRTOS Configuration (menuconfig):
 *   CONFIG_FREERTOS_HZ = 67  (~14.93 ms per tick / round-robin time slice)
 */

#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_err.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

/* Hardware Pin Constants */
#define LED1_RED_PIN         GPIO_NUM_3   /* D1 - Task A (Fault ack) */
#define LED2_GREEN_PIN       GPIO_NUM_4   /* D2 - Task B (Pump-start) */
#define LED3_YELLOW_PIN      GPIO_NUM_5   /* D3 - Task C (Maintenance) */

#define OLED_I2C_PORT        I2C_NUM_0
#define OLED_SDA_PIN         GPIO_NUM_6   /* D4 - Default XIAO I2C SDA */
#define OLED_SCL_PIN         GPIO_NUM_7   /* D5 - Default XIAO I2C SCL */
#define OLED_I2C_ADDR        0x3C         /* Change to 0x3D if blank */
#define OLED_I2C_FREQ_HZ     400000

/* Set to 1 for 128x64 OLED (Task 2 brief), or 0 for 128x32 OLED */
#define OLED_IS_128X64       0
#define OLED_WIDTH           128
#if OLED_IS_128X64
#define OLED_HEIGHT          64
#define OLED_STATUS_PAGE     4
#else
#define OLED_HEIGHT          32
#define OLED_STATUS_PAGE     2
#endif
#define OLED_PAGES           (OLED_HEIGHT / 8)

/* Beacon Timing & Task Constants */
#define BEACON_TASK_PRIORITY 1
#define BEACON_STACK_SIZE    4096
#define BLINK_COUNT          5
#define TASK_A_HALF_PERIOD_US (200 * 1000LL)  /* 200 ms ON / 200 ms OFF */
#define TASK_B_HALF_PERIOD_US (300 * 1000LL)  /* 300 ms ON / 300 ms OFF */
#define TASK_C_HALF_PERIOD_US (100 * 1000LL)  /* 100 ms ON / 100 ms OFF */
#define OLED_REFRESH_MIN_US   (150 * 1000LL)  /* Keep OLED readable without blocking every slice */

typedef struct {
    char id;
    const char *name;
    gpio_num_t led_pin;
    int64_t half_period_us;
} beacon_cfg_t;

static i2c_master_dev_handle_t oled_dev = NULL;
static uint8_t framebuffer[OLED_PAGES][OLED_WIDTH];
static SemaphoreHandle_t oled_mutex = NULL;
static portMUX_TYPE state_mux = portMUX_INITIALIZER_UNLOCKED;

static volatile char last_running_id = 0;
static volatile int64_t last_oled_update_us = 0;
static volatile int active_tasks = 3;
static int64_t start_time_us = 0;

/* 5x7 column-major glyph lookup (bit 0 = top pixel) */
static void get_glyph_5x7(char c, uint8_t out[5])
{
    static const uint8_t blank[5] = {0x00, 0x00, 0x00, 0x00, 0x00};
    const uint8_t *g = blank;

    switch (c) {
        case '-': { static const uint8_t d[5] = {0x08, 0x08, 0x08, 0x08, 0x08}; g = d; break; }
        case ':': { static const uint8_t d[5] = {0x00, 0x36, 0x36, 0x00, 0x00}; g = d; break; }
        case '1': { static const uint8_t d[5] = {0x00, 0x42, 0x7F, 0x40, 0x00}; g = d; break; }
        case 'A': { static const uint8_t d[5] = {0x7E, 0x11, 0x11, 0x11, 0x7E}; g = d; break; }
        case 'B': { static const uint8_t d[5] = {0x7F, 0x49, 0x49, 0x49, 0x36}; g = d; break; }
        case 'C': { static const uint8_t d[5] = {0x3E, 0x41, 0x41, 0x41, 0x22}; g = d; break; }
        case 'D': { static const uint8_t d[5] = {0x7F, 0x41, 0x41, 0x22, 0x1C}; g = d; break; }
        case 'Q': { static const uint8_t d[5] = {0x3E, 0x41, 0x51, 0x21, 0x5E}; g = d; break; }
        case 'R': { static const uint8_t d[5] = {0x7F, 0x09, 0x19, 0x29, 0x46}; g = d; break; }
        case 'T': { static const uint8_t d[5] = {0x01, 0x01, 0x7F, 0x01, 0x01}; g = d; break; }
        case 'a': { static const uint8_t d[5] = {0x20, 0x54, 0x54, 0x54, 0x78}; g = d; break; }
        case 'b': { static const uint8_t d[5] = {0x7F, 0x48, 0x44, 0x44, 0x38}; g = d; break; }
        case 'd': { static const uint8_t d[5] = {0x38, 0x44, 0x44, 0x48, 0x7F}; g = d; break; }
        case 'e': { static const uint8_t d[5] = {0x38, 0x54, 0x54, 0x54, 0x18}; g = d; break; }
        case 'g': { static const uint8_t d[5] = {0x18, 0xA4, 0xA4, 0xA4, 0x7C}; g = d; break; }
        case 'i': { static const uint8_t d[5] = {0x00, 0x44, 0x7D, 0x40, 0x00}; g = d; break; }
        case 'k': { static const uint8_t d[5] = {0x7F, 0x10, 0x28, 0x44, 0x00}; g = d; break; }
        case 'l': { static const uint8_t d[5] = {0x00, 0x41, 0x7F, 0x40, 0x00}; g = d; break; }
        case 'n': { static const uint8_t d[5] = {0x7C, 0x08, 0x04, 0x04, 0x78}; g = d; break; }
        case 'o': { static const uint8_t d[5] = {0x38, 0x44, 0x44, 0x44, 0x38}; g = d; break; }
        case 's': { static const uint8_t d[5] = {0x48, 0x54, 0x54, 0x54, 0x24}; g = d; break; }
        case 'u': { static const uint8_t d[5] = {0x3C, 0x40, 0x40, 0x20, 0x7C}; g = d; break; }
        default:  g = blank; break;
    }

    memcpy(out, g, 5);
}

static void oled_send_cmd_list(const uint8_t *cmds, size_t len)
{
    uint8_t buf[32];
    buf[0] = 0x00;
    memcpy(&buf[1], cmds, len);
    ESP_ERROR_CHECK(i2c_master_transmit(oled_dev, buf, len + 1, -1));
}

static void oled_flush_page(uint8_t page)
{
    uint8_t pos_cmds[] = {(uint8_t)(0xB0 | page), 0x00, 0x10};
    oled_send_cmd_list(pos_cmds, sizeof(pos_cmds));

    uint8_t data_pkt[OLED_WIDTH + 1];
    data_pkt[0] = 0x40;
    memcpy(&data_pkt[1], framebuffer[page], OLED_WIDTH);
    ESP_ERROR_CHECK(i2c_master_transmit(oled_dev, data_pkt, sizeof(data_pkt), -1));
}

static void oled_draw_page_centered(uint8_t page, const char *text)
{
    if (page >= OLED_PAGES) return;

    memset(framebuffer[page], 0, OLED_WIDTH);

    size_t len = strlen(text);
    int text_width = (int)(len * 6) - 1;
    int x = (OLED_WIDTH - text_width) / 2;
    if (x < 0) x = 0;

    for (size_t i = 0; i < len; i++) {
        uint8_t glyph[5];
        get_glyph_5x7(text[i], glyph);
        for (int col = 0; col < 5; col++) {
            if (x + col < OLED_WIDTH) {
                framebuffer[page][x + col] = glyph[col];
            }
        }
        x += 6;
    }

    oled_flush_page(page);
}

static void oled_init(void)
{
    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = OLED_I2C_PORT,
        .sda_io_num = OLED_SDA_PIN,
        .scl_io_num = OLED_SCL_PIN,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    i2c_master_bus_handle_t bus_handle = NULL;
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_cfg, &bus_handle));

    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = OLED_I2C_ADDR,
        .scl_speed_hz = OLED_I2C_FREQ_HZ,
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus_handle, &dev_cfg, &oled_dev));

    static const uint8_t init_cmds[] = {
        0xAE,                                    /* Display OFF */
        0xD5, 0x80,                              /* Clock divide ratio */
        0xA8, (uint8_t)(OLED_HEIGHT - 1),        /* Multiplex ratio (63 or 31) */
        0xD3, 0x00,                              /* Display offset = 0 */
        0x40,                                    /* Start line = 0 */
        0x8D, 0x14,                              /* Enable charge pump */
        0x20, 0x00,                              /* Horizontal addressing mode */
        0xA1,                                    /* Segment remap */
        0xC8,                                    /* COM scan direction */
        0xDA, (OLED_IS_128X64 ? 0x12 : 0x02),    /* COM pins config */
        0x81, 0xCF,                              /* Contrast */
        0xD9, 0xF1,                              /* Pre-charge period */
        0xDB, 0x40,                              /* VCOMH deselect level */
        0xA4,                                    /* Resume from RAM */
        0xA6,                                    /* Normal display */
        0x2E,                                    /* Disable scrolling */
        0xAF                                     /* Display ON */
    };
    oled_send_cmd_list(init_cmds, sizeof(init_cmds));

    memset(framebuffer, 0, sizeof(framebuffer));
    for (uint8_t p = 0; p < OLED_PAGES; p++) {
        oled_flush_page(p);
    }
}

static void leds_init(void)
{
    gpio_config_t io_cfg = {
        .pin_bit_mask = (1ULL << LED1_RED_PIN) |
                        (1ULL << LED2_GREEN_PIN) |
                        (1ULL << LED3_YELLOW_PIN),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&io_cfg));

    gpio_set_level(LED1_RED_PIN, 0);
    gpio_set_level(LED2_GREEN_PIN, 0);
    gpio_set_level(LED3_YELLOW_PIN, 0);
}

/* Logs every ~15 ms context switch to prove round-robin interleaving,
 * and updates the OLED periodically without blocking the ready queue. */
static void report_if_switched(const beacon_cfg_t *cfg)
{
    if (last_running_id != cfg->id) {
        int64_t now_us = esp_timer_get_time();
        bool should_update_oled = false;

        taskENTER_CRITICAL(&state_mux);
        last_running_id = cfg->id;
        if ((now_us - last_oled_update_us) >= OLED_REFRESH_MIN_US) {
            last_oled_update_us = now_us;
            should_update_oled = true;
        }
        taskEXIT_CRITICAL(&state_mux);

        int64_t elapsed_ms = (now_us - start_time_us) / 1000;
        printf("[%4lld ms] %s Running (tick=%lu)\n",
               elapsed_ms, cfg->name, (unsigned long)xTaskGetTickCount());

        if (should_update_oled && xSemaphoreTake(oled_mutex, 0) == pdTRUE) {
            char status[24];
            snprintf(status, sizeof(status), "%s Running", cfg->name);
            oled_draw_page_centered(OLED_STATUS_PAGE, status);
            xSemaphoreGive(oled_mutex);
        }
    }
}

/* Busy-wait polling keeps the task in the Ready state for time-slicing (R3) */
static void poll_wait_us(const beacon_cfg_t *cfg, int64_t duration_us)
{
    int64_t end_us = esp_timer_get_time() + duration_us;
    while (esp_timer_get_time() < end_us) {
        report_if_switched(cfg);
    }
}

static void beacon_task(void *pvParameters)
{
    const beacon_cfg_t *cfg = (const beacon_cfg_t *)pvParameters;

    for (int blink = 0; blink < BLINK_COUNT; blink++) {
        gpio_set_level(cfg->led_pin, 1);
        poll_wait_us(cfg, cfg->half_period_us);

        gpio_set_level(cfg->led_pin, 0);
        poll_wait_us(cfg, cfg->half_period_us);
    }

    /* Ensure LED is OFF when done (R4) */
    gpio_set_level(cfg->led_pin, 0);
    int64_t elapsed_ms = (esp_timer_get_time() - start_time_us) / 1000;
    printf("[%4lld ms] %s Finished (5 blinks) -> vTaskDelete\n", elapsed_ms, cfg->name);

    int remaining = 0;
    taskENTER_CRITICAL(&state_mux);
    remaining = --active_tasks;
    taskEXIT_CRITICAL(&state_mux);

    if (remaining == 0) {
        xSemaphoreTake(oled_mutex, portMAX_DELAY);
        oled_draw_page_centered(OLED_STATUS_PAGE, "All Tasks Done");
        xSemaphoreGive(oled_mutex);
        printf("[%4lld ms] All Tasks Done\n", elapsed_ms);
    }

    vTaskDelete(NULL);
}

static const beacon_cfg_t task_a_cfg = {'A', "Task A", LED1_RED_PIN,    TASK_A_HALF_PERIOD_US};
static const beacon_cfg_t task_b_cfg = {'B', "Task B", LED2_GREEN_PIN,  TASK_B_HALF_PERIOD_US};
static const beacon_cfg_t task_c_cfg = {'C', "Task C", LED3_YELLOW_PIN, TASK_C_HALF_PERIOD_US};

void app_main(void)
{
    leds_init();
    oled_init();

    oled_mutex = xSemaphoreCreateMutex();
    configASSERT(oled_mutex != NULL);

    oled_draw_page_centered(0, "Q1: Round-Robin");

    printf("\n--- Q1: Round-Robin Beacon Controller (configTICK_RATE_HZ = %d, slice ~%.2f ms) ---\n",
           configTICK_RATE_HZ, 1000.0f / (float)configTICK_RATE_HZ);

    start_time_us = esp_timer_get_time();

    /* Create all three tasks at identical priority (R1) */
    xTaskCreate(beacon_task, "TaskA", BEACON_STACK_SIZE, (void *)&task_a_cfg, BEACON_TASK_PRIORITY, NULL);
    xTaskCreate(beacon_task, "TaskB", BEACON_STACK_SIZE, (void *)&task_b_cfg, BEACON_TASK_PRIORITY, NULL);
    xTaskCreate(beacon_task, "TaskC", BEACON_STACK_SIZE, (void *)&task_c_cfg, BEACON_TASK_PRIORITY, NULL);
}