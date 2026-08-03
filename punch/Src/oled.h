/*
 * ST7735S 0.96 inch IPS TFT interface.
 * Wiring: PB3 SCL, PB4 DC, PB5 SDA/MOSI, PB6 RES, PB7 CS.
 * Functions retain the oled_* prefix to preserve the application interface.
 */
#ifndef OLED_H
#define OLED_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    OLED_ACTIVITY_WAIT_CLEAR = 0,
    OLED_ACTIVITY_SEARCHING,
    OLED_ACTIVITY_DRILLING,
    OLED_ACTIVITY_RAISING
} oled_activity_t;

typedef struct {
    uint32_t scl_pin;
    uint32_t dc_pin;
    uint32_t sda_pin;
    uint32_t res_pin;
    uint32_t cs_pin;
} oled_config_t;

void oled_init(const oled_config_t *config);
void oled_show_main_menu(void);
void oled_show_settings(uint32_t punch_time_ms, uint32_t raise_time_ms,
                        uint32_t hole_count, bool sensor_mode,
                        uint32_t selection);
void oled_show_running(uint32_t holes_punched, uint32_t hole_count,
                       oled_activity_t activity, bool sensor_active,
                       bool down_limit_active, bool up_limit_active);
void oled_show_complete(uint32_t hole_count);

#endif

