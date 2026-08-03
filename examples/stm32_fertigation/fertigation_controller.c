#include "fertigation_controller.h"

static bool elapsed(uint32_t now, uint32_t start, uint32_t duration)
{
    return (uint32_t)(now - start) >= duration;
}

static void all_outputs_off(fert_controller_t *controller)
{
    controller->io.set_water_inlet(false);
    controller->io.set_water_pump(false);
    controller->io.set_fertilizer_pump(false);
    controller->io.set_mixer(false);
    controller->io.set_irrigation_valve(false);
    controller->io.set_flush_valve(false);
}

static void change_state(fert_controller_t *controller, fert_state_t state)
{
    controller->state = state;
    controller->state_started_ms = controller->io.millis();
    controller->last_flow_check_ms = controller->state_started_ms;
    controller->last_flow_pulses = controller->io.flow_pulses();
    if (state == FERT_STATE_DOSING) {
        controller->mix_hold_started = false;
    }
}

static void enter_fault(fert_controller_t *controller, fert_fault_t fault)
{
    all_outputs_off(controller);
    controller->fault = fault;
    controller->run_latched = false;
    controller->io.set_alarm(true);
    change_state(controller, FERT_STATE_FAULT);
}

static bool flow_is_valid(fert_controller_t *controller, uint32_t now)
{
    uint32_t pulses = controller->io.flow_pulses();
    uint32_t pulse_delta = pulses - controller->last_flow_pulses;
    uint32_t time_delta = now - controller->last_flow_check_ms;
    float litres = 0.0f;
    float flow_l_min = 0.0f;

    if (time_delta < controller->config.no_flow_timeout_ms ||
        controller->config.flow_pulses_per_litre == 0U) {
        return true;
    }

    litres = (float)pulse_delta /
             (float)controller->config.flow_pulses_per_litre;
    flow_l_min = litres * 60000.0f / (float)time_delta;
    controller->last_flow_check_ms = now;
    controller->last_flow_pulses = pulses;
    return flow_l_min >= controller->config.min_flow_l_min;
}

void fert_controller_init(fert_controller_t *controller,
                          const fert_io_t *io,
                          const fert_config_t *config)
{
    controller->io = *io;
    controller->config = *config;
    controller->state = FERT_STATE_IDLE;
    controller->fault = FERT_FAULT_NONE;
    controller->state_started_ms = controller->io.millis();
    controller->last_flow_check_ms = controller->state_started_ms;
    controller->last_flow_pulses = controller->io.flow_pulses();
    controller->mix_started_ms = controller->state_started_ms;
    controller->mix_hold_started = false;
    controller->run_latched = false;
    all_outputs_off(controller);
    controller->io.set_alarm(false);
}

void fert_controller_task(fert_controller_t *controller)
{
    uint32_t now = controller->io.millis();
    float ec;

    /* Emergency and hard interlocks are checked on every scheduler tick. */
    if (controller->state != FERT_STATE_FAULT) {
        if (controller->io.emergency_stop()) {
            enter_fault(controller, FERT_FAULT_EMERGENCY_STOP);
            return;
        }
        if (controller->io.pressure_alarm()) {
            enter_fault(controller, FERT_FAULT_PRESSURE);
            return;
        }
        if (controller->state != FERT_STATE_IDLE && controller->io.water_low()) {
            enter_fault(controller, FERT_FAULT_WATER_LOW);
            return;
        }
    }

    if (controller->io.stop_requested() && controller->state != FERT_STATE_IDLE) {
        all_outputs_off(controller);
        controller->run_latched = false;
        change_state(controller, FERT_STATE_IDLE);
        return;
    }

    switch (controller->state) {
    case FERT_STATE_IDLE:
        if (controller->io.start_requested()) {
            if (controller->io.water_low()) {
                enter_fault(controller, FERT_FAULT_WATER_LOW);
                return;
            }
            controller->io.set_alarm(false);
            controller->fault = FERT_FAULT_NONE;
            controller->run_latched = true;
            controller->io.set_water_inlet(true);
            change_state(controller, FERT_STATE_FILLING);
        }
        break;

    case FERT_STATE_FILLING:
        if (controller->io.mix_tank_high()) {
            controller->io.set_water_inlet(false);
            controller->io.set_mixer(true);
            change_state(controller, FERT_STATE_DOSING);
        } else if (elapsed(now, controller->state_started_ms,
                          controller->config.fill_timeout_ms)) {
            enter_fault(controller, FERT_FAULT_FILL_TIMEOUT);
        }
        break;

    case FERT_STATE_DOSING:
        controller->io.set_mixer(true);
        ec = controller->io.read_ec_ms_cm();
        if (ec >= controller->config.target_ec_ms_cm -
                  controller->config.ec_tolerance_ms_cm) {
            controller->io.set_fertilizer_pump(false);
            if (!controller->mix_hold_started) {
                controller->mix_hold_started = true;
                controller->mix_started_ms = now;
            }
            if (elapsed(now, controller->mix_started_ms,
                        controller->config.mix_time_ms)) {
                controller->io.set_mixer(false);
                controller->io.set_water_pump(true);
                controller->io.set_irrigation_valve(true);
                change_state(controller, FERT_STATE_IRRIGATING);
            }
        } else {
            controller->io.set_fertilizer_pump(true);
            if (elapsed(now, controller->state_started_ms,
                        controller->config.ec_timeout_ms)) {
                enter_fault(controller, FERT_FAULT_EC_TIMEOUT);
            }
        }
        break;

    case FERT_STATE_IRRIGATING:
        if (!flow_is_valid(controller, now)) {
            enter_fault(controller, FERT_FAULT_NO_FLOW);
        } else if (elapsed(now, controller->state_started_ms,
                           controller->config.irrigation_time_ms)) {
            controller->io.set_irrigation_valve(false);
            controller->io.set_water_pump(false);
            controller->io.set_flush_valve(true);
            change_state(controller, FERT_STATE_FLUSHING);
        }
        break;

    case FERT_STATE_FLUSHING:
        if (elapsed(now, controller->state_started_ms,
                    controller->config.flush_time_ms)) {
            all_outputs_off(controller);
            controller->run_latched = false;
            change_state(controller, FERT_STATE_IDLE);
        }
        break;

    case FERT_STATE_FAULT:
        all_outputs_off(controller);
        /* Clear only after the operator releases the emergency switch. */
        if (!controller->io.emergency_stop() && controller->io.stop_requested()) {
            fert_controller_clear_fault(controller);
        }
        break;

    default:
        enter_fault(controller, FERT_FAULT_PRESSURE);
        break;
    }
}

void fert_controller_clear_fault(fert_controller_t *controller)
{
    all_outputs_off(controller);
    controller->fault = FERT_FAULT_NONE;
    controller->run_latched = false;
    controller->io.set_alarm(false);
    change_state(controller, FERT_STATE_IDLE);
}

fert_state_t fert_controller_state(const fert_controller_t *controller)
{
    return controller->state;
}

fert_fault_t fert_controller_fault(const fert_controller_t *controller)
{
    return controller->fault;
}
