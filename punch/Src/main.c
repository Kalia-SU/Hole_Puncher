/**
 ******************************************************************************
 * @file    main.c
 * @brief   Automatic multi-hole punch controller with ST7735S TFT menu
 ******************************************************************************
 * PA3: cylinder down limit, PA4: cylinder up limit (active low).
 * PA5: KEYA, PA6: KEYB, PA7: KEYC (active low, connect to GND).
 * PB0: motor head limit, PB1: motor tail limit (active low).
 * PB9: hole sensor, PB8: drill valve.
 * PA12 (CAN_TX): motor run/stop output. PA11 is unused.
 * PB3: TFT SCL, PB4: DC, PB5: SDA, PB6: RES, PB7: CS.
 * Reserved expansion: PA8 RS485, PA9/PA10 USART1, PB10/PB11 I2C2.
 * PB12-PB15 remain connected to the board SPI flash.
 */

#include <stdbool.h>
#include <stdint.h>

#include "oled.h"


/* ------------------------------------------------------------- */
/* ------- PART 1: Configuration and Register Definitions------- */
/* ------------------------------------------------------------- */
#define MACHINE_OUTPUTS_ENABLED 1

#define MOTOR_RUN_PIN           12U
#define HOLE_SENSOR_PIN          9U
#define MOTOR_HEAD_LIMIT_PIN      0U
#define MOTOR_TAIL_LIMIT_PIN      1U
#define PUNCH_VALVE_PIN          8U
#define CYLINDER_DOWN_PIN        3U
#define CYLINDER_UP_PIN          4U
#define KEYA_PIN                 5U
#define KEYB_PIN                 6U
#define KEYC_PIN                 7U
#define STATUS_LED_PIN          13U

#define LCD_SCL_PIN              3U
#define LCD_DC_PIN               4U
#define LCD_SDA_PIN              5U
#define LCD_RES_PIN              6U
#define LCD_CS_PIN               7U

#define HOLE_SENSOR_UNBLOCKED_ACTIVE_LOW 1
#define MOTOR_RUN_ACTIVE_HIGH    1
#define PUNCH_ACTIVE_HIGH        1
#define STATUS_LED_ACTIVE_LOW    1

#define SENSOR_DEBOUNCE_MS      10U
#define HOLE_SENSOR_DEBOUNCE_MS 50U
#define BUTTON_DEBOUNCE_MS      25U
#define BUTTON_LONG_PRESS_MS   800U
#define DISPLAY_REFRESH_MIN_INTERVAL_MS 100U

#define DEFAULT_MAX_HOLE_COUNT   19U
#define DEFAULT_PUNCH_COUNT      6U
#define MIN_HOLE_COUNT           1U
#define MAX_HOLE_COUNT         999U
#define MIN_PUNCH_COUNT          0U
#define MAX_PUNCH_COUNT        999U
#define DEFAULT_PUNCH_TIME_MS 3000U
#define DEFAULT_RAISE_TIME_MS  3000U
#define MIN_PUNCH_TIME_MS     1000U
#define MAX_PUNCH_TIME_MS    60000U
#define PUNCH_TIME_STEP_MS    500U

#define SETTINGS_FLASH_ADDRESS 0x0800FC00UL //stores menu settings
#define SETTINGS_MAGIC          0x504E4339UL
#define SELF_TEST_TIMEOUT_MS 120000U
#define SETTINGS_SELECTION_COUNT 6U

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
#define GPIO_INPUT_PULL_UP_DOWN   0x8UL


/* ------------------------------------------------------------- */
/* ------------ PART 2: Data Structures Definitions ------------ */
/* ------------------------------------------------------------- */
typedef enum {
    PUNCH_STATE_MENU = 0,
    PUNCH_STATE_SETTINGS,
    /* 自检相关状态 */
    PUNCH_STATE_SELF_TEST_HOME,        /* 自检：先回到头部 */
    PUNCH_STATE_SELF_TEST_TO_TAIL,     /* 自检：向尾部运行 */
    PUNCH_STATE_SELF_TEST_RETURN_HOME, /* 自检：返回头部并统计孔数 */
    PUNCH_STATE_SELF_TEST_ERROR,       /* 自检失败 */
    /* 正式运行状态 */
    PUNCH_STATE_PREPARE_UP,            /* 准备上升，等待气缸到位 */
    PUNCH_STATE_WAIT_HOLE_CLEAR,       /* 等待孔传感器清除 */
    PUNCH_STATE_SEARCHING_HOLE,        /* 搜索下一个定位孔 */
    PUNCH_STATE_DRILL_DOWN,            /* 气阀下压 */
    PUNCH_STATE_DRILL_UP,              /* 气阀上升 */
    PUNCH_STATE_RETURN_HOME,           /* 返回头部 */
    PUNCH_STATE_COMPLETE               /* 运行完成 */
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

typedef enum {
    SELF_TEST_ERROR_NONE = 0,
    SELF_TEST_ERROR_HOME_TIMEOUT,
    SELF_TEST_ERROR_TAIL_TIMEOUT,
    SELF_TEST_ERROR_RETURN_TIMEOUT,
    SELF_TEST_ERROR_COUNT_MISMATCH
} self_test_error_t;

typedef struct {
    uint32_t max_hole_count;   /* 整条行程的定位孔总数（最大孔数） */
    uint32_t punch_count;      /* 实际需要下压的次数（下压次数） */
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
    uint32_t hole_sensor_changed_ms;
    uint32_t head_limit_changed_ms;
    uint32_t tail_limit_changed_ms;
    uint32_t down_limit_changed_ms;
    uint32_t up_limit_changed_ms;
    /* 孔计数 */
    uint32_t holes_seen;           /* 自检时统计的孔数 */
    uint32_t holes_punched;        /* 正式运行时已过的孔数 */
    uint32_t self_test_holes;      /* 自检实际检测到的孔数 */
    /* 原始传感器状态 */
    bool raw_hole_sensor;
    bool stable_hole_sensor;
    bool raw_head_limit;
    bool stable_head_limit;
    bool raw_tail_limit;
    bool stable_tail_limit;
    bool raw_down_limit;
    bool stable_down_limit;
    bool raw_up_limit;
    bool stable_up_limit;
    /* 气阀控制标志 */
    bool down_limit_armed;
    bool up_limit_armed;
    /* 自检相关 */
    bool self_test_hole_latched;
    bool run_hole_latched;
    bool self_check_passed;        /* 自检是否已通过 */
    bool start_after_home;         /* 回到头部后是否继续运行 */
    /* 运行控制 */
    bool step_requested;
    bool punch_requested;
    self_test_error_t self_test_error;
} punch_controller_t;



volatile uint32_t g_millis;
static punch_controller_t g_controller;
static button_t g_keya_button;
static button_t g_keyb_button;
static button_t g_keyc_button;
static uint32_t g_settings_selection;
static bool g_settings_dirty = false;
static uint32_t g_last_settings_change_ms;

static const oled_config_t g_lcd_config = {
    .scl_pin = LCD_SCL_PIN,
    .dc_pin = LCD_DC_PIN,
    .sda_pin = LCD_SDA_PIN,
    .res_pin = LCD_RES_PIN,
    .cs_pin = LCD_CS_PIN
};



/* ------------------------------------------------------------ */
/* ------------- PART 3: Flash storage operations ------------- */
/* ------------------------------------------------------------ */
static bool settings_valid(const menu_settings_t *settings)
{
    return settings->max_hole_count >= MIN_HOLE_COUNT &&
           settings->max_hole_count <= MAX_HOLE_COUNT &&
           settings->punch_count <= settings->max_hole_count &&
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
    uint32_t words[7];
    uint32_t index;

    words[0] = SETTINGS_MAGIC;
    words[1] = g_controller.settings.max_hole_count;
    words[2] = g_controller.settings.punch_count;
    words[3] = g_controller.settings.punch_time_ms;
    words[4] = g_controller.settings.raise_time_ms;
    words[5] = (uint32_t)g_controller.settings.valve_mode;
    words[6] = words[1] ^ words[2] ^ words[3] ^ words[4] ^ words[5] ^
               0xA5A55A5AUL;

    flash_unlock();
    flash_wait_ready();
    FLASH_SR = FLASH_SR_EOP;
    FLASH_CR |= FLASH_CR_PER;
    FLASH_AR = SETTINGS_FLASH_ADDRESS;
    FLASH_CR |= FLASH_CR_STRT;
    flash_wait_ready();
    FLASH_CR &= ~FLASH_CR_PER;

    for (index = 0U; index < 7U; ++index) {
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
                               stored[5] ^ 0xA5A55A5AUL;

    if (stored[0] != SETTINGS_MAGIC || checksum != stored[6]) {
        return false;
    }

    settings->max_hole_count = stored[1];
    settings->punch_count = stored[2];
    settings->punch_time_ms = stored[3];
    settings->raise_time_ms = stored[4];
    settings->valve_mode = (valve_control_mode_t)stored[5];
    return settings_valid(settings);
}


/* ----------------------------------------------- */
/* -------- PART 4: System Initialization -------- */
/* ----------------------------------------------- */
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



/* ------------------------------------------------ */
/* ---------- PART 5: GPIO configuration ---------- */
/* ------------------------------------------------ */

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


/* ------------------------------------------------ */
/* ------------ PART 6: Sensor reading ------------ */
/* ------------------------------------------------ */

/* PB9 low means unblocked; high means blocked. */
static bool hole_sensor_active(void)
{
    const bool pin_low = (GPIOB_IDR & (1UL << HOLE_SENSOR_PIN)) == 0U;

#if HOLE_SENSOR_UNBLOCKED_ACTIVE_LOW
    return pin_low;
#else
    return !pin_low;
#endif
}

static bool motor_head_limit_active(void)
{
    return (GPIOB_IDR & (1UL << MOTOR_HEAD_LIMIT_PIN)) == 0U;
}

static bool motor_tail_limit_active(void)
{
    return (GPIOB_IDR & (1UL << MOTOR_TAIL_LIMIT_PIN)) == 0U;
}

static bool cylinder_down_active(void)
{
    return (GPIOA_IDR & (1UL << CYLINDER_DOWN_PIN)) == 0U;
}

static bool cylinder_up_active(void)
{
    return (GPIOA_IDR & (1UL << CYLINDER_UP_PIN)) == 0U;
}


/* ----------------------------------------------- */
/* ------------- PART 7: KEY reading ------------- */
/* ----------------------------------------------- */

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

/* ------------------------------------------------ */
/* ------------ PART 8: KEY processing ------------ */
/* ------------------------------------------------ */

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



/* ------------------------------------------------ */
/* ------------ PART 9: Output Control ------------ */
/* ------------------------------------------------ */

static void motor_output_write(bool running)
{
#if MACHINE_OUTPUTS_ENABLED
    const bool output_high = MOTOR_RUN_ACTIVE_HIGH ? running : !running;
    gpioa_write(MOTOR_RUN_PIN, output_high);
#else
    (void)running;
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


/* ------------------------------------------------ */
/* ------- PART 10: Hardware initialization ------- */
/* ------------------------------------------------ */

static void hardware_init(void)
{
    RCC_APB2ENR |= RCC_IOPAEN | RCC_IOPBEN | RCC_IOPCEN;

    /* PA11 不初始化，不使用 */
    /* PB0: 头部限位 */
    gpiob_write(MOTOR_HEAD_LIMIT_PIN, true);
    gpiob_config_pin(MOTOR_HEAD_LIMIT_PIN, GPIO_INPUT_PULL_UP_DOWN);
    /* PB1: 尾部限位 */
    gpiob_write(MOTOR_TAIL_LIMIT_PIN, true);
    gpiob_config_pin(MOTOR_TAIL_LIMIT_PIN, GPIO_INPUT_PULL_UP_DOWN);
    /* PB9: 孔传感器 */
    gpiob_write(HOLE_SENSOR_PIN, true);
    gpiob_config_pin(HOLE_SENSOR_PIN, GPIO_INPUT_PULL_UP_DOWN);

#if MACHINE_OUTPUTS_ENABLED
    /* PA12: 电机运行控制（原 CAN_TX 复用） */
    gpioa_write(MOTOR_RUN_PIN, MOTOR_RUN_ACTIVE_HIGH == 0);
    gpioa_config_pin(MOTOR_RUN_PIN, GPIO_OUTPUT_PP_2MHZ);
    /* PB8: 气阀输出 */
    gpiob_write(PUNCH_VALVE_PIN, PUNCH_ACTIVE_HIGH == 0);
    gpiob_config_pin(PUNCH_VALVE_PIN, GPIO_OUTPUT_PP_2MHZ);
#else
    (void)MOTOR_RUN_PIN;
#endif

    /* PA3: 下压限位 */
    gpioa_write(CYLINDER_DOWN_PIN, true);
    gpioa_config_pin(CYLINDER_DOWN_PIN, GPIO_INPUT_PULL_UP_DOWN);
    /* PA4: 上升限位 */
    gpioa_write(CYLINDER_UP_PIN, true);
    gpioa_config_pin(CYLINDER_UP_PIN, GPIO_INPUT_PULL_UP_DOWN);
    /* PA5: KEYA */
    gpioa_write(KEYA_PIN, true);
    gpioa_config_pin(KEYA_PIN, GPIO_INPUT_PULL_UP_DOWN);
    /* PA6: KEYB */
    gpioa_write(KEYB_PIN, true);
    gpioa_config_pin(KEYB_PIN, GPIO_INPUT_PULL_UP_DOWN);
    /* PA7: KEYC */
    gpioa_write(KEYC_PIN, true);
    gpioa_config_pin(KEYC_PIN, GPIO_INPUT_PULL_UP_DOWN);

    /* 状态指示灯 */
    status_led_write(false);
    GPIOC_CRH = (GPIOC_CRH & ~(0xFUL << 20U)) |
                (GPIO_OUTPUT_PP_2MHZ << 20U);

    SYSTICK_LOAD = 8000U - 1U;
    SYSTICK_VAL = 0U;
    SYSTICK_CTRL = 0x7U;
}



/* ------------------------------------------------------ */
/* -------- PART 11: Controller State Management -------- */
/* ------------------------------------------------------ */

static void controller_enter(punch_state_t state, uint32_t now)
{
    g_controller.state = state;
    g_controller.state_started_ms = now;

    if ((state == PUNCH_STATE_MENU) || (state == PUNCH_STATE_SETTINGS) ||
        (state == PUNCH_STATE_COMPLETE)) {
        g_controller.step_requested = false;
        g_controller.punch_requested = false;
    }
}

static void debounce_input(bool raw_value, bool *raw_state,
                           bool *stable_state, uint32_t *changed_ms,
                           uint32_t debounce_ms, uint32_t now)
{
    if (raw_value != *raw_state) {
        *raw_state = raw_value;
        *changed_ms = now;
    }

    if ((*stable_state != *raw_state) &&
        (elapsed_ms(now, *changed_ms) >= debounce_ms)) {
        *stable_state = *raw_state;
    }
}

static void controller_init(uint32_t now)
{
    const bool hole_sensor = hole_sensor_active();
    const bool down_limit = cylinder_down_active();
    const bool up_limit = cylinder_up_active();

    /* 加载或初始化设置 */
    g_controller.settings.max_hole_count = DEFAULT_MAX_HOLE_COUNT;
    g_controller.settings.punch_count = DEFAULT_PUNCH_COUNT;
    g_controller.settings.punch_time_ms = DEFAULT_PUNCH_TIME_MS;
    g_controller.settings.raise_time_ms = DEFAULT_RAISE_TIME_MS;
    g_controller.settings.valve_mode = DEFAULT_VALVE_CONTROL_MODE;
    (void)settings_load(&g_controller.settings);

    /* 初始化传感器状态 */
    g_controller.hole_sensor_changed_ms = now;
    g_controller.head_limit_changed_ms = now;
    g_controller.tail_limit_changed_ms = now;
    g_controller.down_limit_changed_ms = now;
    g_controller.up_limit_changed_ms = now;
    g_controller.raw_hole_sensor = hole_sensor;
    g_controller.stable_hole_sensor = hole_sensor;
    g_controller.raw_head_limit = motor_head_limit_active();
    g_controller.stable_head_limit = g_controller.raw_head_limit;
    g_controller.raw_tail_limit = motor_tail_limit_active();
    g_controller.stable_tail_limit = g_controller.raw_tail_limit;
    g_controller.raw_down_limit = down_limit;
    g_controller.stable_down_limit = down_limit;
    g_controller.raw_up_limit = up_limit;
    g_controller.stable_up_limit = up_limit;

    /* 初始化控制标志 */
    g_controller.down_limit_armed = false;
    g_controller.up_limit_armed = false;
    g_controller.self_test_hole_latched = hole_sensor;
    g_controller.run_hole_latched = hole_sensor;
    g_controller.self_check_passed = false;
    g_controller.start_after_home = false;
    g_controller.step_requested = false;
    g_controller.punch_requested = false;

    /* 初始化计数 */
    g_controller.holes_seen = 0U;
    g_controller.holes_punched = 0U;
    g_controller.self_test_holes = 0U;

    /* 自检标志：上电后未通过 */
    g_controller.self_check_passed = false;
    g_controller.self_test_error = SELF_TEST_ERROR_NONE;

    g_settings_selection = 0U;
    controller_enter(PUNCH_STATE_MENU, now);
}

static void controller_update_inputs(uint32_t now)
{
    debounce_input(hole_sensor_active(),
                   &g_controller.raw_hole_sensor,
                   &g_controller.stable_hole_sensor,
                   &g_controller.hole_sensor_changed_ms,
                   HOLE_SENSOR_DEBOUNCE_MS, now);
    debounce_input(motor_head_limit_active(),
                   &g_controller.raw_head_limit,
                   &g_controller.stable_head_limit,
                   &g_controller.head_limit_changed_ms,
                   SENSOR_DEBOUNCE_MS, now);
    debounce_input(motor_tail_limit_active(),
                   &g_controller.raw_tail_limit,
                   &g_controller.stable_tail_limit,
                   &g_controller.tail_limit_changed_ms,
                   SENSOR_DEBOUNCE_MS, now);
    debounce_input(cylinder_down_active(),
                   &g_controller.raw_down_limit,
                   &g_controller.stable_down_limit,
                   &g_controller.down_limit_changed_ms,
                   SENSOR_DEBOUNCE_MS, now);
    debounce_input(cylinder_up_active(),
                   &g_controller.raw_up_limit,
                   &g_controller.stable_up_limit,
                   &g_controller.up_limit_changed_ms,
                   SENSOR_DEBOUNCE_MS, now);
}




/* ------------------------------------------------ */
/* ---------- PART 12: Controller action ---------- */
/* ------------------------------------------------ */

/* A low-to-high transition marks the next blocked interval. */
static bool hole_sensor_detected_once(bool *latched)
{
    if (g_controller.stable_hole_sensor) {
        if (!*latched) {
            *latched = true;
            return true;
        }
    } else {
        *latched = false;
    }

    return false;
}

/**
 * @brief 从头部开始运行（正式运行入口）
 * @param now 当前时间
 */
static void controller_begin_from_head(uint32_t now)
{
    g_controller.holes_seen = 0U;
    g_controller.holes_punched = 0U;
    g_controller.step_requested = false;
    g_controller.punch_requested = false;
    g_controller.down_limit_armed = false;
    g_controller.up_limit_armed = false;
    g_controller.run_hole_latched = g_controller.stable_hole_sensor;

    if (g_controller.settings.valve_mode == VALVE_CONTROL_TIMED) {
        /* Timed control always starts by searching for a hole. */
        controller_enter(PUNCH_STATE_SEARCHING_HOLE, now);
    } else if (g_controller.stable_up_limit) {
        controller_enter(PUNCH_STATE_SEARCHING_HOLE, now);
    } else {
        controller_enter(PUNCH_STATE_PREPARE_UP, now);
    }
}

/**
 * @brief 请求返回头部
 * @param now 当前时间
 */
static void controller_request_home(uint32_t now)
{
    g_controller.step_requested = true;
    g_controller.punch_requested = false;
    controller_enter(PUNCH_STATE_RETURN_HOME, now);
}

/**
 * @brief 自检失败处理
 * @param error 错误类型
 * @param now 当前时间
 */
static void controller_self_test_fail(self_test_error_t error, uint32_t now)
{
    g_controller.self_test_error = error;
    g_controller.self_check_passed = false;
    g_controller.step_requested = false;
    g_controller.punch_requested = false;
    g_controller.start_after_home = false;
    motor_output_write(false);
    controller_enter(PUNCH_STATE_SELF_TEST_ERROR, now);
}

/**
 * @brief 启动运行。自检未通过时先自检，自检通过后直接正式运行。
 * @param now 当前时间
 */
static void controller_start(uint32_t now)
{
    g_controller.holes_seen = 0U;
    g_controller.holes_punched = 0U;
    g_controller.self_test_holes = 0U;
    g_controller.self_test_hole_latched = g_controller.stable_hole_sensor;
    g_controller.run_hole_latched = g_controller.stable_hole_sensor;
    g_controller.self_test_error = SELF_TEST_ERROR_NONE;
    g_controller.step_requested = false;
    g_controller.punch_requested = false;
    g_controller.start_after_home = false;

    if (g_controller.self_check_passed) {
        if (g_controller.stable_head_limit) {
            controller_begin_from_head(now);
        } else {
            g_controller.start_after_home = true;
            controller_request_home(now);
        }
        return;
    }

    controller_enter(PUNCH_STATE_SELF_TEST_TO_TAIL, now);
}

/**
 * @brief 返回菜单
 * @param now 当前时间
 */
static void controller_return_to_menu(uint32_t now)
{
    g_controller.holes_seen = 0U;
    g_controller.holes_punched = 0U;
    g_controller.self_test_holes = 0U;
    g_controller.self_test_hole_latched = g_controller.stable_hole_sensor;
    g_controller.run_hole_latched = g_controller.stable_hole_sensor;
    g_controller.self_test_error = SELF_TEST_ERROR_NONE;
    g_controller.step_requested = false;
    g_controller.punch_requested = false;
    g_controller.start_after_home = false;
    g_settings_selection = 0U;
    motor_output_write(false);
    controller_enter(PUNCH_STATE_MENU, now);
}
/* ---------------------------------------------- */
/* ---------- PART 13: Change Settings ---------- */
/* ---------------------------------------------- */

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
    bool changed = false;

    switch (g_settings_selection) {
    case 0U:
        {
            const uint32_t old_value = g_controller.settings.punch_time_ms;
            adjust_time(&g_controller.settings.punch_time_ms, increment);
            changed = (old_value != g_controller.settings.punch_time_ms);
        }
        break;
    case 1U:
        {
            const uint32_t old_value = g_controller.settings.raise_time_ms;
            adjust_time(&g_controller.settings.raise_time_ms, increment);
            changed = (old_value != g_controller.settings.raise_time_ms);
        }
        break;
    case 2U:
        {
            const uint32_t old_value = g_controller.settings.max_hole_count;

            if (increment &&
                (g_controller.settings.max_hole_count < MAX_HOLE_COUNT)) {
                ++g_controller.settings.max_hole_count;
            } else if (!increment &&
                       (g_controller.settings.max_hole_count > MIN_HOLE_COUNT)) {
                --g_controller.settings.max_hole_count;
            }

            changed = (old_value != g_controller.settings.max_hole_count);
            if (g_controller.settings.punch_count >
                g_controller.settings.max_hole_count) {
                g_controller.settings.punch_count =
                    g_controller.settings.max_hole_count;
                changed = true;
            }
            if (changed) {
                g_controller.self_check_passed = false;
                g_controller.self_test_error = SELF_TEST_ERROR_NONE;
            }
        }
        break;
    case 3U:
        {
            const uint32_t old_value = g_controller.settings.punch_count;

            if (increment &&
                (g_controller.settings.punch_count <
                 g_controller.settings.max_hole_count)) {
                ++g_controller.settings.punch_count;
            } else if (!increment &&
                       (g_controller.settings.punch_count > MIN_PUNCH_COUNT)) {
                --g_controller.settings.punch_count;
            }
            changed = (old_value != g_controller.settings.punch_count);
        }
        break;
    case 4U:
        changed = (g_controller.settings.valve_mode != VALVE_CONTROL_TIMED);
        g_controller.settings.valve_mode = VALVE_CONTROL_TIMED;
        break;
    case 5U:
    default:
        changed = (g_controller.settings.valve_mode != VALVE_CONTROL_SENSORS);
        g_controller.settings.valve_mode = VALVE_CONTROL_SENSORS;
        break;
    }

    if (changed) {
        g_settings_dirty = true;
        g_last_settings_change_ms = g_millis;
    }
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

    if ((g_controller.state == PUNCH_STATE_MENU) ||
        (g_controller.state == PUNCH_STATE_COMPLETE)) {
        if (keya_event == BUTTON_EVENT_SHORT) {
            controller_start(now);
        } else if (keyb_event == BUTTON_EVENT_SHORT) {
            controller_enter(PUNCH_STATE_SETTINGS, now);
        }
        return;
    }

    if (g_controller.state == PUNCH_STATE_SELF_TEST_ERROR) {
        return;
    }

    if (g_controller.state == PUNCH_STATE_SETTINGS) {
        if (keya_event == BUTTON_EVENT_LONG) {
            /* Long KEYA switches between parameter and valve categories. */
            if (g_settings_selection < 4U) {
                g_settings_selection = 4U;
            } else {
                g_settings_selection = 0U;
            }
        } else if (keyb_event == BUTTON_EVENT_LONG) {
            /* Long KEYB cycles only within the current category. */
            if (g_settings_selection < 4U) {
                g_settings_selection =
                    (g_settings_selection + 1U) % 4U;
            } else {
                g_settings_selection =
                    (g_settings_selection == 4U) ? 5U : 4U;
                settings_adjust(true);
            }
        } else if (keya_event == BUTTON_EVENT_SHORT) {
            settings_adjust(true);
        } else if (keyb_event == BUTTON_EVENT_SHORT) {
            settings_adjust(false);
        }
    }
}


/* ----------------------------------------------- */
/* ---------- PART 14: Controller state ---------- */
/* ----------------------------------------------- */
static void controller_task(uint32_t now)
{
    bool valve_motion_complete = false;

    controller_update_inputs(now);
    button_task(now);

    switch (g_controller.state) {
    case PUNCH_STATE_MENU:
    case PUNCH_STATE_SETTINGS:
    case PUNCH_STATE_COMPLETE:
        g_controller.step_requested = false;
        g_controller.punch_requested = false;
        break;

    case PUNCH_STATE_SELF_TEST_TO_TAIL:
        g_controller.step_requested = true;
        g_controller.punch_requested = false;
        if (g_controller.stable_tail_limit) {
            g_controller.self_test_holes = 0U;
            /* Start return counting fresh, including a hole at the tail. */
            g_controller.self_test_hole_latched = false;
            controller_enter(PUNCH_STATE_SELF_TEST_RETURN_HOME, now);
        } else if (elapsed_ms(now, g_controller.state_started_ms) >=
                   SELF_TEST_TIMEOUT_MS) {
            controller_self_test_fail(SELF_TEST_ERROR_TAIL_TIMEOUT, now);
        }
        break;

    case PUNCH_STATE_SELF_TEST_RETURN_HOME:
        g_controller.step_requested = true;
        g_controller.punch_requested = false;
        if (hole_sensor_detected_once(&g_controller.self_test_hole_latched)) {
            ++g_controller.self_test_holes;
        }
        if (g_controller.stable_head_limit) {
            g_controller.step_requested = false;
            if (g_controller.self_test_holes ==
                g_controller.settings.max_hole_count) {
                g_controller.self_check_passed = true;
                controller_begin_from_head(now);
            } else {
                controller_self_test_fail(SELF_TEST_ERROR_COUNT_MISMATCH, now);
            }
        } else if (elapsed_ms(now, g_controller.state_started_ms) >=
                   SELF_TEST_TIMEOUT_MS) {
            controller_self_test_fail(SELF_TEST_ERROR_RETURN_TIMEOUT, now);
        }
        break;

    case PUNCH_STATE_SELF_TEST_ERROR:
        g_controller.step_requested = false;
        g_controller.punch_requested = false;
        break;

    case PUNCH_STATE_PREPARE_UP:
        /* Sensor mode only: wait for PA4 before starting the material. */
        g_controller.step_requested = false;
        g_controller.punch_requested = false;
        if ((g_controller.settings.valve_mode == VALVE_CONTROL_TIMED) ||
            g_controller.stable_up_limit) {
            controller_enter(PUNCH_STATE_SEARCHING_HOLE, now);
        }
        break;

    case PUNCH_STATE_WAIT_HOLE_CLEAR:
        g_controller.step_requested = true;
        g_controller.punch_requested = false;
        if (g_controller.stable_tail_limit) {
            controller_request_home(now);
        } else if (!g_controller.stable_hole_sensor) {
            g_controller.run_hole_latched = false;
            controller_enter(PUNCH_STATE_SEARCHING_HOLE, now);
        }
        break;

    case PUNCH_STATE_SEARCHING_HOLE:
        g_controller.step_requested = true;
        g_controller.punch_requested = false;
        if (g_controller.stable_tail_limit) {
            controller_request_home(now);
            break;
        }

        if (hole_sensor_detected_once(&g_controller.run_hole_latched)) {
            ++g_controller.holes_seen;
            if (g_controller.holes_seen <= g_controller.settings.punch_count) {
                g_controller.step_requested = false;
                g_controller.punch_requested = true;
                g_controller.down_limit_armed = !g_controller.stable_down_limit;
                controller_enter(PUNCH_STATE_DRILL_DOWN, now);
            }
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
            g_controller.up_limit_armed = !g_controller.stable_up_limit;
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
            if (g_controller.holes_punched < g_controller.settings.punch_count) {
                ++g_controller.holes_punched;
            }

            if (g_controller.stable_tail_limit) {
                controller_request_home(now);
            } else if (!g_controller.stable_hole_sensor) {
                g_controller.run_hole_latched = false;
                controller_enter(PUNCH_STATE_SEARCHING_HOLE, now);
            } else {
                controller_enter(PUNCH_STATE_WAIT_HOLE_CLEAR, now);
            }
        }
        break;

    case PUNCH_STATE_RETURN_HOME:
        g_controller.step_requested = true;
        g_controller.punch_requested = false;
        if (g_controller.stable_head_limit) {
            g_controller.step_requested = false;
            if (g_controller.start_after_home) {
                g_controller.start_after_home = false;
                controller_begin_from_head(now);
            } else {
                controller_enter(PUNCH_STATE_COMPLETE, now);
            }
        }
        break;

    default:
        g_controller.step_requested = false;
        g_controller.punch_requested = false;
        break;
    }

    motor_output_write(g_controller.step_requested);
    punch_output_write(g_controller.punch_requested);
}




/* ---------------------------------------------- */
/* ---------- PART 15: Display and LED ---------- */
/* ---------------------------------------------- */
static void display_task(uint32_t now)
{
    static bool has_drawn;
    static uint32_t last_draw_ms;
    static punch_state_t shown_state;
    static uint32_t shown_max_hole_count;
    static uint32_t shown_punch_count;
    static uint32_t shown_punch_time_ms;
    static uint32_t shown_raise_time_ms;
    static uint32_t shown_holes_seen;
    static uint32_t shown_holes_punched;
    static uint32_t shown_self_test_holes;
    static uint32_t shown_selection;
    static valve_control_mode_t shown_valve_mode;
    static self_test_error_t shown_self_test_error;
    static bool shown_hole_sensor;
    static bool shown_head_limit;
    static bool shown_tail_limit;
    static bool shown_down_limit;
    static bool shown_up_limit;

    /* PB9 changes must not redraw the display while self-test is counting. */
    if (has_drawn && shown_state == PUNCH_STATE_SELF_TEST_RETURN_HOME &&
        g_controller.state == PUNCH_STATE_SELF_TEST_RETURN_HOME) {
        return;
    }

    /* Keep the last page while PA4 is pending. */
    if (g_controller.state == PUNCH_STATE_PREPARE_UP) {
        return;
    }

    /* Timed control rises physically without a separate OLED page. */
    if ((g_controller.state == PUNCH_STATE_DRILL_UP) &&
        (g_controller.settings.valve_mode == VALVE_CONTROL_TIMED)) {
        return;
    }

    if (has_drawn && shown_state == g_controller.state &&
        elapsed_ms(now, last_draw_ms) < DISPLAY_REFRESH_MIN_INTERVAL_MS) {
        return;
    }

    if (has_drawn && shown_state == g_controller.state &&
        shown_max_hole_count == g_controller.settings.max_hole_count &&
        shown_punch_count == g_controller.settings.punch_count &&
        shown_punch_time_ms == g_controller.settings.punch_time_ms &&
        shown_raise_time_ms == g_controller.settings.raise_time_ms &&
        shown_holes_seen == g_controller.holes_seen &&
        shown_holes_punched == g_controller.holes_punched &&
        shown_self_test_holes == g_controller.self_test_holes &&
        shown_selection == g_settings_selection &&
        shown_valve_mode == g_controller.settings.valve_mode &&
        shown_self_test_error == g_controller.self_test_error &&
        shown_hole_sensor == g_controller.stable_hole_sensor &&
        shown_head_limit == g_controller.stable_head_limit &&
        shown_tail_limit == g_controller.stable_tail_limit &&
        shown_down_limit == g_controller.stable_down_limit &&
        shown_up_limit == g_controller.stable_up_limit) {
        return;
    }

    has_drawn = true;
    shown_state = g_controller.state;
    shown_max_hole_count = g_controller.settings.max_hole_count;
    shown_punch_count = g_controller.settings.punch_count;
    shown_punch_time_ms = g_controller.settings.punch_time_ms;
    shown_raise_time_ms = g_controller.settings.raise_time_ms;
    shown_holes_seen = g_controller.holes_seen;
    shown_holes_punched = g_controller.holes_punched;
    shown_self_test_holes = g_controller.self_test_holes;
    shown_selection = g_settings_selection;
    shown_valve_mode = g_controller.settings.valve_mode;
    shown_self_test_error = g_controller.self_test_error;
    shown_hole_sensor = g_controller.stable_hole_sensor;
    shown_head_limit = g_controller.stable_head_limit;
    shown_tail_limit = g_controller.stable_tail_limit;
    shown_down_limit = g_controller.stable_down_limit;
    shown_up_limit = g_controller.stable_up_limit;
    last_draw_ms = now;

    switch (g_controller.state) {
    case PUNCH_STATE_MENU:
        oled_show_main_menu();
        break;
    case PUNCH_STATE_SETTINGS:
        oled_show_settings(g_controller.settings.punch_time_ms,
                           g_controller.settings.raise_time_ms,
                           g_controller.settings.max_hole_count,
                           g_controller.settings.punch_count,
                           g_controller.settings.valve_mode ==
                               VALVE_CONTROL_SENSORS,
                           g_settings_selection);
        break;
    case PUNCH_STATE_SELF_TEST_TO_TAIL:
        oled_show_self_test(g_controller.settings.max_hole_count,
                            g_controller.self_test_holes, "TAIL");
        break;
    case PUNCH_STATE_SELF_TEST_RETURN_HOME:
        oled_show_self_test(g_controller.settings.max_hole_count,
                            g_controller.self_test_holes, "BACK");
        break;
    case PUNCH_STATE_SELF_TEST_ERROR:
        if (g_controller.self_test_error == SELF_TEST_ERROR_COUNT_MISMATCH) {
            oled_show_self_test_error(g_controller.settings.max_hole_count,
                                      g_controller.self_test_holes);
        } else {
            oled_show_self_test(g_controller.settings.max_hole_count,
                                g_controller.self_test_holes, "ERROR");
        }
        break;
    case PUNCH_STATE_PREPARE_UP:
        oled_show_running(g_controller.holes_seen,
                          g_controller.settings.max_hole_count,
                          OLED_ACTIVITY_STARTING,
                          g_controller.settings.valve_mode == VALVE_CONTROL_SENSORS,
                          g_controller.stable_hole_sensor,
                          g_controller.stable_down_limit,
                          g_controller.stable_up_limit);
        break;
    case PUNCH_STATE_WAIT_HOLE_CLEAR:
    case PUNCH_STATE_SEARCHING_HOLE:
        oled_show_running(g_controller.holes_seen,
                          g_controller.settings.max_hole_count,
                          OLED_ACTIVITY_SEARCHING,
                          g_controller.settings.valve_mode == VALVE_CONTROL_SENSORS,
                          g_controller.stable_hole_sensor,
                          g_controller.stable_down_limit,
                          g_controller.stable_up_limit);
        break;
    case PUNCH_STATE_DRILL_DOWN:
        oled_show_running(g_controller.holes_seen,
                          g_controller.settings.max_hole_count,
                          OLED_ACTIVITY_DRILLING,
                          g_controller.settings.valve_mode == VALVE_CONTROL_SENSORS,
                          g_controller.stable_hole_sensor,
                          g_controller.stable_down_limit,
                          g_controller.stable_up_limit);
        break;
    case PUNCH_STATE_DRILL_UP:
        oled_show_running(g_controller.holes_seen,
                          g_controller.settings.max_hole_count,
                          OLED_ACTIVITY_RAISING,
                          g_controller.settings.valve_mode ==
                              VALVE_CONTROL_SENSORS,
                          g_controller.stable_hole_sensor,
                          g_controller.stable_down_limit,
                          g_controller.stable_up_limit);
        break;
    case PUNCH_STATE_RETURN_HOME:
        oled_show_running(g_controller.holes_seen,
                          g_controller.settings.max_hole_count,
                          OLED_ACTIVITY_RAISING,
                          g_controller.settings.valve_mode == VALVE_CONTROL_SENSORS,
                          g_controller.stable_hole_sensor,
                          g_controller.stable_down_limit,
                          g_controller.stable_up_limit);
        break;
    case PUNCH_STATE_COMPLETE:
    default:
        oled_show_complete(g_controller.settings.max_hole_count);
        break;
    }
}

static void status_led_task(uint32_t now)
{
    bool on = false;

    switch (g_controller.state) {
    case PUNCH_STATE_MENU:
        on = ((now / 500U) & 1U) != 0U;
        break;
    case PUNCH_STATE_SETTINGS:
        on = ((now / 500U) & 1U) != 0U;
        break;
    case PUNCH_STATE_SELF_TEST_TO_TAIL:
    case PUNCH_STATE_SELF_TEST_RETURN_HOME:
        on = ((now / 300U) & 1U) != 0U;
        break;
    case PUNCH_STATE_SELF_TEST_ERROR:
        on = ((now / 200U) & 1U) != 0U;
        break;
    case PUNCH_STATE_PREPARE_UP:
        on = ((now / 150U) & 1U) != 0U;
        break;
    case PUNCH_STATE_WAIT_HOLE_CLEAR:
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
    case PUNCH_STATE_RETURN_HOME:
        on = ((now / 150U) & 1U) != 0U;
        break;
    case PUNCH_STATE_COMPLETE:
    default:
        on = true;
        break;
    }

    status_led_write(on);
}



/* ------------------------------------------------- */
/* ----------------- PART 16: Main ----------------- */
/* ------------------------------------------------- */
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

            if (g_settings_dirty) {
                if(elapsed_ms(now, g_last_settings_change_ms) >= 5000U){
                    settings_save();
                    g_settings_dirty = false;
                }
            }
        }

        __asm volatile ("wfi");
    }
}