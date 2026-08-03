#include "fertigation_controller.h"

/* Replace these functions with STM32 HAL GPIO/ADC/timer code. */
static bool read_start(void) { return false; }
static bool read_stop(void) { return false; }
static bool read_emergency(void) { return false; }
static bool read_water_low(void) { return false; }
static bool read_tank_high(void) { return false; }
static bool read_pressure_alarm(void) { return false; }
static float read_ec(void) { return 0.0f; }
static float read_ph(void) { return 7.0f; }
static uint32_t read_flow_pulses(void) { return 0U; }
static void write_output(bool on) { (void)on; }
static uint32_t board_millis(void) { return 0U; }

static fert_controller_t fert_controller;

void fertigation_init(void)
{
    const fert_io_t io = {
        .start_requested = read_start,
        .stop_requested = read_stop,
        .emergency_stop = read_emergency,
        .water_low = read_water_low,
        .mix_tank_high = read_tank_high,
        .pressure_alarm = read_pressure_alarm,
        .read_ec_ms_cm = read_ec,
        .read_ph = read_ph,
        .flow_pulses = read_flow_pulses,
        .set_water_inlet = write_output,
        .set_water_pump = write_output,
        .set_fertilizer_pump = write_output,
        .set_mixer = write_output,
        .set_irrigation_valve = write_output,
        .set_flush_valve = write_output,
        .set_alarm = write_output,
        .millis = board_millis
    };
    const fert_config_t config = {
        .fill_timeout_ms = 5UL * 60UL * 1000UL,
        .mix_time_ms = 30UL * 1000UL,
        .irrigation_time_ms = 10UL * 60UL * 1000UL,
        .flush_time_ms = 60UL * 1000UL,
        .no_flow_timeout_ms = 5000UL,
        .ec_timeout_ms = 120UL * 1000UL,
        .target_ec_ms_cm = 1.80f,
        .ec_tolerance_ms_cm = 0.05f,
        .min_flow_l_min = 2.0f,
        .flow_pulses_per_litre = 450UL
    };

    fert_controller_init(&fert_controller, &io, &config);
}

void fertigation_10ms_task(void)
{
    fert_controller_task(&fert_controller);
}
