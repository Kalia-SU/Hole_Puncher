#ifndef FERTIGATION_CONTROLLER_H
#define FERTIGATION_CONTROLLER_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    FERT_STATE_IDLE = 0,
    FERT_STATE_FILLING,
    FERT_STATE_DOSING,
    FERT_STATE_IRRIGATING,
    FERT_STATE_FLUSHING,
    FERT_STATE_FAULT
} fert_state_t;

typedef enum {
    FERT_FAULT_NONE = 0,
    FERT_FAULT_EMERGENCY_STOP,
    FERT_FAULT_WATER_LOW,
    FERT_FAULT_TANK_OVERFLOW,
    FERT_FAULT_NO_FLOW,
    FERT_FAULT_PRESSURE,
    FERT_FAULT_FILL_TIMEOUT,
    FERT_FAULT_EC_TIMEOUT
} fert_fault_t;

typedef struct {
    /* Hardware reads. Values are engineering units where applicable. */
    bool (*start_requested)(void);
    bool (*stop_requested)(void);
    bool (*emergency_stop)(void);
    bool (*water_low)(void);
    bool (*mix_tank_high)(void);
    bool (*pressure_alarm)(void);
    float (*read_ec_ms_cm)(void);
    float (*read_ph)(void);
    uint32_t (*flow_pulses)(void);

    /* Hardware writes. Each function should be fail-safe on MCU reset. */
    void (*set_water_inlet)(bool on);
    void (*set_water_pump)(bool on);
    void (*set_fertilizer_pump)(bool on);
    void (*set_mixer)(bool on);
    void (*set_irrigation_valve)(bool on);
    void (*set_flush_valve)(bool on);
    void (*set_alarm)(bool on);
    uint32_t (*millis)(void);
} fert_io_t;

typedef struct {
    uint32_t fill_timeout_ms;
    uint32_t mix_time_ms;
    uint32_t irrigation_time_ms;
    uint32_t flush_time_ms;
    uint32_t no_flow_timeout_ms;
    uint32_t ec_timeout_ms;
    float target_ec_ms_cm;
    float ec_tolerance_ms_cm;
    float min_flow_l_min;
    uint32_t flow_pulses_per_litre;
} fert_config_t;

typedef struct {
    fert_io_t io;
    fert_config_t config;
    fert_state_t state;
    fert_fault_t fault;
    uint32_t state_started_ms;
    uint32_t last_flow_check_ms;
    uint32_t last_flow_pulses;
    uint32_t mix_started_ms;
    bool mix_hold_started;
    bool run_latched;
} fert_controller_t;

void fert_controller_init(fert_controller_t *controller,
                          const fert_io_t *io,
                          const fert_config_t *config);
void fert_controller_task(fert_controller_t *controller);
void fert_controller_clear_fault(fert_controller_t *controller);
fert_state_t fert_controller_state(const fert_controller_t *controller);
fert_fault_t fert_controller_fault(const fert_controller_t *controller);

#endif
