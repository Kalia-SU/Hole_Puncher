/**
 ******************************************************************************
 * @file    main.c
 * @brief   Automatic multi-hole punch controller with ST7735S TFT menu
 ******************************************************************************
 *
 * PA3: cylinder down limit, PA4: cylinder up limit (active low).
 * PA5: KEYA, PA6: KEYB, PA7: KEYC (active low, connect to GND).
 * PB9: hole sensor, PB2: drill valve.
 * PA11 (CAN_RX): motor direction, PA12 (CAN_TX): step pulse.
 * PB3: TFT SCL, PB4: DC, PB5: SDA, PB6: RES, PB7: CS.
 * Reserved expansion: PA8 RS485, PA9/PA10 USART1, PB10/PB11 I2C2.
 * PB12-PB15 remain connected to the board SPI flash.
 */

#include <stdbool.h>
#include <stdint.h>

#include "oled.h"

/* Outputs must connect to external drivers, never directly to motor/valve loads. */
#define MACHINE_OUTPUTS_ENABLED 1

#define DIR_PIN                 11U
#define STEP_PIN                12U
#define POSITION_SENSOR_PIN      9U
#define PUNCH_VALVE_PIN          2U
#define CYLINDER_DOWN_PIN        3U
#define CYLINDER_UP_PIN          4U
#define KEYA_PIN                 5U
#define KEYB_PIN                 6U
#define KEYC_PIN                 7U
#define STATUS_LED_PIN          13U

/* PA0-PA2 remain available for future expansion. */

#define LCD_SCL_PIN              3U
#define LCD_DC_PIN               4U
#define LCD_SDA_PIN              5U
#define LCD_RES_PIN              6U
#define LCD_CS_PIN               7U

#define DIR_FORWARD_HIGH         1
#define STEP_ACTIVE_HIGH         1
#define PUNCH_ACTIVE_HIGH        1
#define STATUS_LED_ACTIVE_LOW    1

#define SENSOR_DEBOUNCE_MS      10U
#define BUTTON_DEBOUNCE_MS      25U
#define BUTTON_LONG_PRESS_MS   800U
#define STEP_HALF_PERIOD_MS      2U

#define DEFAULT_HOLE_COUNT       6U
#define MIN_HOLE_COUNT           1U
#define MAX_HOLE_COUNT         999U
#define DEFAULT_PUNCH_TIME_MS 10000U
#define DEFAULT_RAISE_TIME_MS  10000U
#define MIN_PUNCH_TIME_MS     1000U
#define MAX_PUNCH_TIME_MS    60000U
#define PUNCH_TIME_STEP_MS    3000U

/* The final 1-KB flash page stores menu settings across reset/power cycles. */
#define SETTINGS_FLASH_ADDRESS 0x0800FC00UL
#define SETTINGS_MAGIC          0x504E4348UL

#define REG32(address) (*(volatile uint32_t *)(uintptr_t)(address))
#define RCC_APB2ENR  REG32(0x40021018UL)

#define GPIOA_CRL    REG32(0x40010800UL)
#define GPIOA_CRH    REG32(0x40010804UL)
#define GPIOA_IDR    REG32(0x40010808UL)
#define GPIOA_BSRR   REG32(0x40010810UL)
#define GPIOA_BRR    REG32(0x40010814UL)

#define GPIOB_CRL    REG32(0x40010C00UL)
#define GPIOB_CRH    REG32(0x40010C04UL)
#define GPIOB_IDR    REG32(0x40010C08UL)
#define GPIOB_BSRR   REG32(0x40010C10UL)
#define GPIOB_BRR    REG32(0x40010C14UL)

#define GPIOC_CRH    REG32(0x40011004UL)
#define GPIOC_BSRR   REG32(0x40011010UL)
#define GPIOC_BRR    REG32(0x40011014UL)

#define FLASH_KEYR   REG32(0x40022004UL)
#define FLASH_SR     REG32(0x4002200CUL)
#define FLASH_CR     REG32(0x40022010UL)
#define FLASH_AR     REG32(0x40022014UL)

#define FLASH_SR_BSY    (1UL << 0)
#define FLASH_SR_EOP    (1UL << 5)
#define FLASH_CR_PG     (1UL << 0)
#define FLASH_CR_PER    (1UL << 1)
#define FLASH_CR_STRT   (1UL << 6)
#define FLASH_CR_LOCK   (1UL << 7)

#define SYSTICK_CTRL REG32(0xE000E010UL)
#define SYSTICK_LOAD REG32(0xE000E014UL)
#define SYSTICK_VAL  REG32(0xE000E018UL)

#define RCC_IOPAEN               (1UL << 2)
#define RCC_IOPBEN               (1UL << 3)
#define RCC_IOPCEN               (1UL << 4)
#define GPIO_OUTPUT_PP_2MHZ       0x2UL
#define GPIO_INPUT_FLOATING       0x4UL
#define GPIO_INPUT_PULL_UP_DOWN   0x8UL

typedef enum {
    PUNCH_STATE_MENU = 0,
    PUNCH_STATE_SETTINGS,
    PUNCH_STATE_PREPARE_UP,
    PUNCH_STATE_WAIT_SENSOR_CLEAR,
    PUNCH_STATE_SEARCHING_HOLE,
    PUNCH_STATE_DRILL_DOWN,
    PUNCH_STATE_DRILL_UP,
    PUNCH_STATE_COMPLETE_REVERSED
} punch_state_t;

typedef enum {
    BUTTON_EVENT_NONE = 0,
    BUTTON_EVENT_SHORT,
    BUTTON_EVENT_LONG
} button_event_t;

typedef enum {
    VALVE_CONTROL_SENSORS = 0,
    VALVE_CONTROL_TIMED
} valve_control_mode_t;

#define DEFAULT_VALVE_CONTROL_MODE VALVE_CONTROL_SENSORS

typedef struct {
    uint32_t hole_count;
    uint32_t punch_time_ms;
    uint32_t raise_time_ms;
    valve_control_mode_t valve_mode;
} menu_settings_t;

typedef struct {
    bool raw_pressed;
    bool stable_pressed;
    bool long_reported;
    uint32_t raw_changed_ms;
    uint32_t pressed_ms;
} button_t;

typedef struct {
    punch_state_t state;
    menu_settings_t settings;
    uint32_t state_started_ms;
    uint32_t position_changed_ms;
    uint32_t down_limit_changed_ms;
    uint32_t up_limit_changed_ms;
    uint32_t holes_punched;
    bool raw_position;
    bool stable_position;
    bool raw_down_limit;
    bool stable_down_limit;
    bool raw_up_limit;
    bool stable_up_limit;
    bool down_limit_armed;
    bool up_limit_armed;
    bool direction_forward;
    bool step_requested;
    bool punch_requested;
} punch_controller_t;

volatile uint32_t g_millis;
static punch_controller_t g_controller;
static button_t g_keya_button;
static button_t g_keyb_button;
static button_t g_keyc_button;
static uint32_t g_settings_selection;

static const oled_config_t g_lcd_config = {
    .scl_pin = LCD_SCL_PIN,
    .dc_pin = LCD_DC_PIN,
    .sda_pin = LCD_SDA_PIN,
    .res_pin = LCD_RES_PIN,
    .cs_pin = LCD_CS_PIN
};

#if MACHINE_OUTPUTS_ENABLED
static bool g_step_active;
static uint32_t g_step_changed_ms;
#endif

static bool settings_valid(const menu_settings_t *settings)
{
    return settings->hole_count >= MIN_HOLE_COUNT &&
           settings->hole_count <= MAX_HOLE_COUNT &&
           settings->punch_time_ms >= MIN_PUNCH_TIME_MS &&
           settings->punch_time_ms <= MAX_PUNCH_TIME_MS &&
           settings->raise_time_ms >= MIN_PUNCH_TIME_MS &&
           settings->raise_time_ms <= MAX_PUNCH_TIME_MS &&
           settings->valve_mode <= VALVE_CONTROL_TIMED;
}

static void flash_wait_ready(void)
{
    while ((FLASH_SR & FLASH_SR_BSY) != 0U) {
    }
}

static void flash_unlock(void)
{
    if ((FLASH_CR & FLASH_CR_LOCK) != 0U) {
        FLASH_KEYR = 0x45670123UL;
        FLASH_KEYR = 0xCDEF89ABUL;
    }
}

static void flash_lock(void)
{
    FLASH_CR |= FLASH_CR_LOCK;
}

static bool flash_write_halfword(uint32_t address, uint16_t value)
{
    flash_wait_ready();
    FLASH_SR = FLASH_SR_EOP;
    FLASH_CR |= FLASH_CR_PG;
    *(volatile uint16_t *)(uintptr_t)address = value;
    flash_wait_ready();
    FLASH_CR &= ~FLASH_CR_PG;
    return (*(volatile uint16_t *)(uintptr_t)address == value);
}

static void settings_save(void)
{
    uint32_t words[6];
    uint32_t index;

    words[0] = SETTINGS_MAGIC;
    words[1] = g_controller.settings.hole_count;
    words[2] = g_controller.settings.punch_time_ms;
    words[3] = g_controller.settings.raise_time_ms;
    words[4] = (uint32_t)g_controller.settings.valve_mode;
    words[5] = words[1] ^ words[2] ^ words[3] ^ words[4] ^ 0xA5A55A5AUL;

    flash_unlock();
    flash_wait_ready();
    FLASH_SR = FLASH_SR_EOP;
    FLASH_CR |= FLASH_CR_PER;
    FLASH_AR = SETTINGS_FLASH_ADDRESS;
    FLASH_CR |= FLASH_CR_STRT;
    flash_wait_ready();
    FLASH_CR &= ~FLASH_CR_PER;

    for (index = 0U; index < 6U; ++index) {
        (void)flash_write_halfword(SETTINGS_FLASH_ADDRESS + index * 4U,
                                    (uint16_t)(words[index] & 0xFFFFU));
        (void)flash_write_halfword(SETTINGS_FLASH_ADDRESS + index * 4U + 2U,
                                    (uint16_t)(words[index] >> 16U));
    }
    flash_lock();
}

static bool settings_load(menu_settings_t *settings)
{
    const volatile uint32_t *stored =
        (const volatile uint32_t *)(uintptr_t)SETTINGS_FLASH_ADDRESS;
    const uint32_t checksum = stored[1] ^ stored[2] ^ stored[3] ^ stored[4] ^
                               0xA5A55A5AUL;

    if (stored[0] != SETTINGS_MAGIC || checksum != stored[5]) {
        return false;
    }

    settings->hole_count = stored[1];
    settings->punch_time_ms = stored[2];
    settings->raise_time_ms = stored[3];
    settings->valve_mode = (valve_control_mode_t)stored[4];
    return settings_valid(settings);
}

void SystemInit(void)
{
}

void SysTick_Handler(void)
{
    ++g_millis;
}

static uint32_t elapsed_ms(uint32_t now, uint32_t started)
{
    return now - started;
}

static void gpioa_config_pin(uint32_t pin, uint32_t mode)
{
    const uint32_t shift = (pin & 7U) * 4U;

    if (pin < 8U) {
        GPIOA_CRL = (GPIOA_CRL & ~(0xFUL << shift)) | (mode << shift);
    } else {
        GPIOA_CRH = (GPIOA_CRH & ~(0xFUL << shift)) | (mode << shift);
    }
}

static void gpioa_write(uint32_t pin, bool high)
{
    if (high) {
        GPIOA_BSRR = 1UL << pin;
    } else {
        GPIOA_BRR = 1UL << pin;
    }
}

static void gpiob_config_pin(uint32_t pin, uint32_t mode)
{
    const uint32_t shift = (pin & 7U) * 4U;

    if (pin < 8U) {
        GPIOB_CRL = (GPIOB_CRL & ~(0xFUL << shift)) | (mode << shift);
    } else {
        GPIOB_CRH = (GPIOB_CRH & ~(0xFUL << shift)) | (mode << shift);
    }
}

static void gpiob_write(uint32_t pin, bool high)
{
    if (high) {
        GPIOB_BSRR = 1UL << pin;
    } else {
        GPIOB_BRR = 1UL << pin;
    }
}

static void status_led_write(bool on)
{
    const bool pin_high = STATUS_LED_ACTIVE_LOW ? !on : on;

    if (pin_high) {
        GPIOC_BSRR = 1UL << STATUS_LED_PIN;
    } else {
        GPIOC_BRR = 1UL << STATUS_LED_PIN;
    }
}

static bool position_sensor_active(void)
{
    return (GPIOB_IDR & (1UL << POSITION_SENSOR_PIN)) == 0U;
}

static bool cylinder_down_active(void)
{
    return (GPIOA_IDR & (1UL << CYLINDER_DOWN_PIN)) == 0U;
}

static bool cylinder_up_active(void)
{
    return (GPIOA_IDR & (1UL << CYLINDER_UP_PIN)) == 0U;
}

static bool keya_pressed(void)
{
    return (GPIOA_IDR & (1UL << KEYA_PIN)) == 0U;
}

static bool keyb_pressed(void)
{
    return (GPIOA_IDR & (1UL << KEYB_PIN)) == 0U;
}

static bool keyc_pressed(void)
{
    return (GPIOA_IDR & (1UL << KEYC_PIN)) == 0U;
}

static void button_init(button_t *button, bool pressed, uint32_t now)
{
    button->raw_pressed = pressed;
    button->stable_pressed = pressed;
    button->long_reported = false;
    button->raw_changed_ms = now;
    button->pressed_ms = now;
}

static button_event_t button_update(button_t *button, bool raw_pressed,
                                    uint32_t now)
{
    button_event_t event = BUTTON_EVENT_NONE;

    if (raw_pressed != button->raw_pressed) {
        button->raw_pressed = raw_pressed;
        button->raw_changed_ms = now;
    }

    if ((button->stable_pressed != button->raw_pressed) &&
        (elapsed_ms(now, button->raw_changed_ms) >= BUTTON_DEBOUNCE_MS)) {
        button->stable_pressed = button->raw_pressed;

        if (button->stable_pressed) {
            button->pressed_ms = now;
            button->long_reported = false;
        } else if (!button->long_reported) {
            event = BUTTON_EVENT_SHORT;
        }
    }

    if (button->stable_pressed && !button->long_reported &&
        (elapsed_ms(now, button->pressed_ms) >= BUTTON_LONG_PRESS_MS)) {
        button->long_reported = true;
        event = BUTTON_EVENT_LONG;
    }

    return event;
}
static void motion_output_task(uint32_t now, bool forward, bool stepping)
{
#if MACHINE_OUTPUTS_ENABLED
    const bool direction_high = DIR_FORWARD_HIGH ? forward : !forward;
    const bool step_inactive_high = STEP_ACTIVE_HIGH ? false : true;

    gpioa_write(DIR_PIN, direction_high);

    g_step_changed_ms = now;
    gpioa_write(STEP_PIN, !stepping);
    return;

    // if (!stepping) {
    //     g_step_active = false;
    //     g_step_changed_ms = now;
    //     gpioa_write(STEP_PIN, step_inactive_high);
    //     return;
    // } 

    // if (elapsed_ms(now, g_step_changed_ms) >= STEP_HALF_PERIOD_MS) {
    //     g_step_changed_ms = now;
    //     g_step_active = !g_step_active;
    //     gpioa_write(STEP_PIN,
    //                 g_step_active ? (STEP_ACTIVE_HIGH != 0) :
    //                                 step_inactive_high);
    // }
#else
    (void)now;
    (void)forward;
    (void)stepping;
#endif
}

static void punch_output_write(bool down)
{
#if MACHINE_OUTPUTS_ENABLED
    const bool output_high = PUNCH_ACTIVE_HIGH ? down : !down;
    gpiob_write(PUNCH_VALVE_PIN, output_high);
#else
    (void)down;
#endif
}

static void hardware_init(void)
{
    RCC_APB2ENR |= RCC_IOPAEN | RCC_IOPBEN | RCC_IOPCEN;

    gpiob_write(POSITION_SENSOR_PIN, true);
    gpiob_config_pin(POSITION_SENSOR_PIN, GPIO_INPUT_PULL_UP_DOWN);

#if MACHINE_OUTPUTS_ENABLED
    gpioa_write(DIR_PIN, DIR_FORWARD_HIGH != 0);
    gpioa_write(STEP_PIN, STEP_ACTIVE_HIGH == 0);
    gpiob_write(PUNCH_VALVE_PIN, PUNCH_ACTIVE_HIGH == 0);
    gpioa_config_pin(DIR_PIN, GPIO_OUTPUT_PP_2MHZ);
    gpioa_config_pin(STEP_PIN, GPIO_OUTPUT_PP_2MHZ);
    gpiob_config_pin(PUNCH_VALVE_PIN, GPIO_OUTPUT_PP_2MHZ);
    g_step_active = false;
    g_step_changed_ms = 0U;
#else
    gpioa_config_pin(DIR_PIN, GPIO_INPUT_FLOATING);
    gpioa_config_pin(STEP_PIN, GPIO_INPUT_FLOATING);
    gpiob_config_pin(PUNCH_VALVE_PIN, GPIO_INPUT_FLOATING);
#endif

    gpioa_write(CYLINDER_DOWN_PIN, true);
    gpioa_config_pin(CYLINDER_DOWN_PIN, GPIO_INPUT_PULL_UP_DOWN);
    gpioa_write(CYLINDER_UP_PIN, true);
    gpioa_config_pin(CYLINDER_UP_PIN, GPIO_INPUT_PULL_UP_DOWN);
    gpioa_write(KEYA_PIN, true);
    gpioa_config_pin(KEYA_PIN, GPIO_INPUT_PULL_UP_DOWN);
    gpioa_write(KEYB_PIN, true);
    gpioa_config_pin(KEYB_PIN, GPIO_INPUT_PULL_UP_DOWN);
    gpioa_write(KEYC_PIN, true);
    gpioa_config_pin(KEYC_PIN, GPIO_INPUT_PULL_UP_DOWN);

    status_led_write(false);
    GPIOC_CRH = (GPIOC_CRH & ~(0xFUL << 20U)) |
                (GPIO_OUTPUT_PP_2MHZ << 20U);

    SYSTICK_LOAD = 8000U - 1U;
    SYSTICK_VAL = 0U;
    SYSTICK_CTRL = 0x7U;
}

static void controller_enter(punch_state_t state, uint32_t now)
{
    g_controller.state = state;
    g_controller.state_started_ms = now;

    if ((state == PUNCH_STATE_MENU) || (state == PUNCH_STATE_SETTINGS)) {
        g_controller.step_requested = false;
        g_controller.punch_requested = false;
    }
}

static void debounce_input(bool raw_value, bool *raw_state,
                           bool *stable_state, uint32_t *changed_ms,
                           uint32_t now)
{
    if (raw_value != *raw_state) {
        *raw_state = raw_value;
        *changed_ms = now;
    }

    if ((*stable_state != *raw_state) &&
        (elapsed_ms(now, *changed_ms) >= SENSOR_DEBOUNCE_MS)) {
        *stable_state = *raw_state;
    }
}

static void controller_init(uint32_t now)
{
    const bool position = position_sensor_active();
    const bool down_limit = cylinder_down_active();
    const bool up_limit = cylinder_up_active();

    g_controller.settings.hole_count = DEFAULT_HOLE_COUNT;
    g_controller.settings.punch_time_ms = DEFAULT_PUNCH_TIME_MS;
    g_controller.settings.raise_time_ms = DEFAULT_RAISE_TIME_MS;
    g_controller.settings.valve_mode = DEFAULT_VALVE_CONTROL_MODE;
    (void)settings_load(&g_controller.settings);
    g_controller.position_changed_ms = now;
    g_controller.down_limit_changed_ms = now;
    g_controller.up_limit_changed_ms = now;
    g_controller.raw_position = position;
    g_controller.stable_position = position;
    g_controller.raw_down_limit = down_limit;
    g_controller.stable_down_limit = down_limit;
    g_controller.raw_up_limit = up_limit;
    g_controller.stable_up_limit = up_limit;
    g_controller.down_limit_armed = false;
    g_controller.up_limit_armed = false;
    g_controller.direction_forward = true;
    g_controller.step_requested = false;
    g_controller.punch_requested = false;
    g_controller.holes_punched = 0U;
    g_settings_selection = 0U;
    controller_enter(PUNCH_STATE_MENU, now);
}

static void controller_update_inputs(uint32_t now)
{
    debounce_input(position_sensor_active(),
                   &g_controller.raw_position,
                   &g_controller.stable_position,
                   &g_controller.position_changed_ms, now);
    debounce_input(cylinder_down_active(),
                   &g_controller.raw_down_limit,
                   &g_controller.stable_down_limit,
                   &g_controller.down_limit_changed_ms, now);
    debounce_input(cylinder_up_active(),
                   &g_controller.raw_up_limit,
                   &g_controller.stable_up_limit,
                   &g_controller.up_limit_changed_ms, now);
}

static void controller_start(uint32_t now)
{
    g_controller.holes_punched = 0U;
    g_controller.direction_forward = true;
    g_controller.step_requested = false;
    g_controller.punch_requested = false;
    g_controller.down_limit_armed = false;
    g_controller.up_limit_armed = false;

    if (g_controller.settings.valve_mode == VALVE_CONTROL_SENSORS) {
        controller_enter(PUNCH_STATE_PREPARE_UP, now);
    } else if (g_controller.stable_position) {
        g_controller.punch_requested = true;
        controller_enter(PUNCH_STATE_DRILL_DOWN, now);
    } else {
        controller_enter(PUNCH_STATE_SEARCHING_HOLE, now);
    }
}

static void controller_return_to_menu(uint32_t now)
{
    g_controller.direction_forward = true;
    g_controller.holes_punched = 0U;
    g_settings_selection = 0U;
    controller_enter(PUNCH_STATE_MENU, now);
}

static void adjust_time(uint32_t *value, bool increment)
{
    if (increment && (*value <= (MAX_PUNCH_TIME_MS - PUNCH_TIME_STEP_MS))) {
        *value += PUNCH_TIME_STEP_MS;
    } else if (!increment &&
               (*value >= (MIN_PUNCH_TIME_MS + PUNCH_TIME_STEP_MS))) {
        *value -= PUNCH_TIME_STEP_MS;
    }
}

static void settings_adjust(bool increment)
{
    switch (g_settings_selection) {
    case 0U:
        adjust_time(&g_controller.settings.punch_time_ms, increment);
        break;
    case 1U:
        adjust_time(&g_controller.settings.raise_time_ms, increment);
        break;
    case 2U:
        if (increment &&
            (g_controller.settings.hole_count < MAX_HOLE_COUNT)) {
            ++g_controller.settings.hole_count;
        } else if (!increment &&
                   (g_controller.settings.hole_count > MIN_HOLE_COUNT)) {
            --g_controller.settings.hole_count;
        }
        break;
    case 3U:
        g_controller.settings.valve_mode =
            increment ? VALVE_CONTROL_TIMED : VALVE_CONTROL_SENSORS;
        break;
    case 4U:
    default:
        g_controller.settings.valve_mode =
            increment ? VALVE_CONTROL_SENSORS : VALVE_CONTROL_TIMED;
        break;
    }

    settings_save();
}

static void button_task(uint32_t now)
{
    const button_event_t keya_event =
        button_update(&g_keya_button, keya_pressed(), now);
    const button_event_t keyb_event =
        button_update(&g_keyb_button, keyb_pressed(), now);
    const button_event_t keyc_event =
        button_update(&g_keyc_button, keyc_pressed(), now);

    if (keyc_event != BUTTON_EVENT_NONE) {
        controller_return_to_menu(now);
        return;
    }

    if (g_controller.state == PUNCH_STATE_MENU) {
        if (keya_event == BUTTON_EVENT_SHORT) {
            controller_start(now);
        } else if (keyb_event == BUTTON_EVENT_SHORT) {
            controller_enter(PUNCH_STATE_SETTINGS, now);
        }
        return;
    }

    if (g_controller.state == PUNCH_STATE_SETTINGS) {
        if (keya_event == BUTTON_EVENT_LONG) {
            if (g_settings_selection < 3U) {
                g_settings_selection =
                    (g_controller.settings.valve_mode ==
                     VALVE_CONTROL_SENSORS) ? 4U : 3U;
            } else {
                g_settings_selection = 0U;
            }
        } else if (keyb_event == BUTTON_EVENT_LONG) {
            if (g_settings_selection < 3U) {
                g_settings_selection = (g_settings_selection + 1U) % 3U;
            } else {
                g_settings_selection =
                    (g_settings_selection == 3U) ? 4U : 3U;
                g_controller.settings.valve_mode =
                    (g_settings_selection == 4U) ?
                        VALVE_CONTROL_SENSORS : VALVE_CONTROL_TIMED;
                settings_save();
            }
        } else if (keya_event == BUTTON_EVENT_SHORT) {
            settings_adjust(true);
        } else if (keyb_event == BUTTON_EVENT_SHORT) {
            settings_adjust(false);
        }
    }
}

static void controller_task(uint32_t now)
{
    bool valve_motion_complete = false;

    controller_update_inputs(now);
    button_task(now);

    switch (g_controller.state) {
    case PUNCH_STATE_MENU:
    case PUNCH_STATE_SETTINGS:
        g_controller.step_requested = false;
        g_controller.punch_requested = false;
        break;

    case PUNCH_STATE_PREPARE_UP:
        g_controller.step_requested = false;
        g_controller.punch_requested = false;
        if (g_controller.stable_position) {
            g_controller.down_limit_armed =
                !g_controller.stable_down_limit;
            g_controller.punch_requested = true;
            controller_enter(PUNCH_STATE_DRILL_DOWN, now);
        } else if (g_controller.stable_up_limit &&
                   !g_controller.stable_down_limit) {
            controller_enter(PUNCH_STATE_SEARCHING_HOLE, now);
        }
        break;

    case PUNCH_STATE_WAIT_SENSOR_CLEAR:
        g_controller.step_requested = true;
        g_controller.punch_requested = false;
        if (!g_controller.stable_position) {
            controller_enter(PUNCH_STATE_SEARCHING_HOLE, now);
        }
        break;

    case PUNCH_STATE_SEARCHING_HOLE:
        g_controller.step_requested = !g_controller.raw_position;
        g_controller.punch_requested = false;
        if (g_controller.holes_punched >=
            g_controller.settings.hole_count) {
            g_controller.direction_forward = false;
            g_controller.step_requested = false;
            controller_enter(PUNCH_STATE_COMPLETE_REVERSED, now);
        } else if (g_controller.stable_position) {
            g_controller.step_requested = false;
            g_controller.punch_requested = true;
            g_controller.down_limit_armed =
                !g_controller.stable_down_limit;
            controller_enter(PUNCH_STATE_DRILL_DOWN, now);
        }
        break;

    case PUNCH_STATE_DRILL_DOWN:
        g_controller.step_requested = false;
        g_controller.punch_requested = true;
        if (g_controller.settings.valve_mode == VALVE_CONTROL_TIMED) {
            valve_motion_complete =
                elapsed_ms(now, g_controller.state_started_ms) >=
                g_controller.settings.punch_time_ms;
        } else {
            if (!g_controller.stable_down_limit) {
                g_controller.down_limit_armed = true;
            }
            valve_motion_complete = g_controller.down_limit_armed &&
                                    g_controller.stable_down_limit;
        }
        if (valve_motion_complete) {
            g_controller.punch_requested = false;
            g_controller.up_limit_armed =
                !g_controller.stable_up_limit;
            controller_enter(PUNCH_STATE_DRILL_UP, now);
        }
        break;

    case PUNCH_STATE_DRILL_UP:
        g_controller.step_requested = false;
        g_controller.punch_requested = false;
        if (g_controller.settings.valve_mode == VALVE_CONTROL_TIMED) {
            valve_motion_complete =
                elapsed_ms(now, g_controller.state_started_ms) >=
                g_controller.settings.raise_time_ms;
        } else {
            if (!g_controller.stable_up_limit) {
                g_controller.up_limit_armed = true;
            }
            valve_motion_complete = g_controller.up_limit_armed &&
                                    g_controller.stable_up_limit;
        }
        if (valve_motion_complete) {
            if (g_controller.holes_punched <
                g_controller.settings.hole_count) {
                ++g_controller.holes_punched;
            }
            if (g_controller.holes_punched >=
                g_controller.settings.hole_count) {
                g_controller.direction_forward = false;
                controller_enter(PUNCH_STATE_COMPLETE_REVERSED, now);
            } else {
                controller_enter(PUNCH_STATE_WAIT_SENSOR_CLEAR, now);
            }
        }
        break;

    case PUNCH_STATE_COMPLETE_REVERSED:
    default:
        g_controller.direction_forward = false;
        g_controller.step_requested = true;
        g_controller.punch_requested = false;
        break;
    }

    motion_output_task(now, g_controller.direction_forward,
                       g_controller.step_requested);
    punch_output_write(g_controller.punch_requested);
}

static void display_task(uint32_t now)
{
    static bool has_drawn;
    static punch_state_t shown_state;
    static uint32_t shown_hole_count;
    static uint32_t shown_punch_time_ms;
    static uint32_t shown_raise_time_ms;
    static uint32_t shown_holes_punched;
    static uint32_t shown_selection;
    static valve_control_mode_t shown_valve_mode;
    static bool shown_position;
    static bool shown_down_limit;
    static bool shown_up_limit;

    (void)now;

    if (has_drawn && shown_state == g_controller.state &&
        shown_hole_count == g_controller.settings.hole_count &&
        shown_punch_time_ms == g_controller.settings.punch_time_ms &&
        shown_raise_time_ms == g_controller.settings.raise_time_ms &&
        shown_holes_punched == g_controller.holes_punched &&
        shown_selection == g_settings_selection &&
        shown_valve_mode == g_controller.settings.valve_mode &&
        shown_position == g_controller.stable_position &&
        shown_down_limit == g_controller.stable_down_limit &&
        shown_up_limit == g_controller.stable_up_limit) {
        return;
    }

    has_drawn = true;
    shown_state = g_controller.state;
    shown_hole_count = g_controller.settings.hole_count;
    shown_punch_time_ms = g_controller.settings.punch_time_ms;
    shown_raise_time_ms = g_controller.settings.raise_time_ms;
    shown_holes_punched = g_controller.holes_punched;
    shown_selection = g_settings_selection;
    shown_valve_mode = g_controller.settings.valve_mode;
    shown_position = g_controller.stable_position;
    shown_down_limit = g_controller.stable_down_limit;
    shown_up_limit = g_controller.stable_up_limit;

    switch (g_controller.state) {
    case PUNCH_STATE_MENU:
        oled_show_main_menu();
        break;
    case PUNCH_STATE_SETTINGS:
        oled_show_settings(g_controller.settings.punch_time_ms,
                           g_controller.settings.raise_time_ms,
                           g_controller.settings.hole_count,
                           g_controller.settings.valve_mode ==
                               VALVE_CONTROL_SENSORS,
                           g_settings_selection);
        break;
    case PUNCH_STATE_PREPARE_UP:
        oled_show_running(g_controller.holes_punched,
                          g_controller.settings.hole_count,
                          OLED_ACTIVITY_RAISING,
                          g_controller.stable_position,
                          g_controller.stable_down_limit,
                          g_controller.stable_up_limit);
        break;
    case PUNCH_STATE_WAIT_SENSOR_CLEAR:
        oled_show_running(g_controller.holes_punched,
                          g_controller.settings.hole_count,
                          OLED_ACTIVITY_WAIT_CLEAR,
                          g_controller.stable_position,
                          g_controller.stable_down_limit,
                          g_controller.stable_up_limit);
        break;
    case PUNCH_STATE_SEARCHING_HOLE:
        oled_show_running(g_controller.holes_punched,
                          g_controller.settings.hole_count,
                          OLED_ACTIVITY_SEARCHING,
                          g_controller.stable_position,
                          g_controller.stable_down_limit,
                          g_controller.stable_up_limit);
        break;
    case PUNCH_STATE_DRILL_DOWN:
        oled_show_running(g_controller.holes_punched,
                          g_controller.settings.hole_count,
                          OLED_ACTIVITY_DRILLING,
                          g_controller.stable_position,
                          g_controller.stable_down_limit,
                          g_controller.stable_up_limit);
        break;
    case PUNCH_STATE_DRILL_UP:
        oled_show_running(g_controller.holes_punched,
                          g_controller.settings.hole_count,
                          OLED_ACTIVITY_RAISING,
                          g_controller.stable_position,
                          g_controller.stable_down_limit,
                          g_controller.stable_up_limit);
        break;
    case PUNCH_STATE_COMPLETE_REVERSED:
    default:
        oled_show_complete(g_controller.settings.hole_count);
        break;
    }
}

static void status_led_task(uint32_t now)
{
    bool on = false;

    switch (g_controller.state) {
    case PUNCH_STATE_MENU:
    case PUNCH_STATE_SETTINGS:
        on = ((now / 500U) & 1U) != 0U;
        break;
    case PUNCH_STATE_PREPARE_UP:
        on = ((now / 150U) & 1U) != 0U;
        break;
    case PUNCH_STATE_WAIT_SENSOR_CLEAR:
        on = ((now / 250U) & 1U) != 0U;
        break;
    case PUNCH_STATE_SEARCHING_HOLE:
        on = false;
        break;
    case PUNCH_STATE_DRILL_DOWN:
        on = ((now / 100U) & 1U) != 0U;
        break;
    case PUNCH_STATE_DRILL_UP:
        on = ((now / 150U) & 1U) != 0U;
        break;
    case PUNCH_STATE_COMPLETE_REVERSED:
    default:
        on = true;
        break;
    }

    status_led_write(on);
}

int main(void)
{
    uint32_t last_task_ms;

    hardware_init();
    oled_init(&g_lcd_config);
    controller_init(g_millis);
    button_init(&g_keya_button, keya_pressed(), g_millis);
    button_init(&g_keyb_button, keyb_pressed(), g_millis);
    button_init(&g_keyc_button, keyc_pressed(), g_millis);
    last_task_ms = g_millis;

    for (;;) {
        const uint32_t now = g_millis;

        if (now != last_task_ms) {
            last_task_ms = now;
            controller_task(now);
            status_led_task(now);
            display_task(now);
        }

        __asm volatile ("wfi");
    }
}