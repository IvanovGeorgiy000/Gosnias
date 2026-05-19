/* =============================================================================
 * sard_manager.c — диспетчер симуляции САРД.
 *
 * Содержит главный цикл симуляции с шагом DT (требование п.2 — xx_manager.c).
 * Один шаг = одна итерация в реальной системе управления (по факту 20 мс).
 *
 * Порядок выполнения подсистем за один шаг:
 *   1. apply_input   — внешние команды попадают в System;
 *   2. cu_step       — контроллер вычисляет команду клапану;
 *   3. physics_step  — физика двигает клапан, эволюционирует давление;
 *   4. update_bus    — свежие данные с датчиков копируются в шину;
 *   5. update_state  — обновление состояния FSM;
 *   6. update_output — формирование выходных слов (BNR/BCD/DW) и CAS.
 * ============================================================================= */

#include "sard_defs.h"

/* -----------------------------------------------------------------------------
 * Обновление внутренней шины (Phys -> CU).
 * Все аналоговые сигналы датчиков и дискретные признаки попадают в Bus_t,
 * откуда их читает контроллер на следующем такте.
 * --------------------------------------------------------------------------- */
void sard_update_bus(System *sys)
{
    sys->bus.sensor1_voltage = sys->sensor1.voltage;
    sys->bus.sensor2_voltage = sys->sensor2.voltage;
    sys->bus.sensor1_powered = sys->sensor1.powered;
    sys->bus.sensor2_powered = sys->sensor2.powered;
    sys->bus.valve_stuck_flag = sys->valve.stuck;
}

/* -----------------------------------------------------------------------------
 * Формирование CAS-сообщений (Crew Alerting System).
 * Анализирует биты DW и выставляет короткие текстовые сообщения, как на
 * реальном EICAS/ECAM-табло.
 * --------------------------------------------------------------------------- */
static void update_cas_messages(System *sys)
{
    int n = 0;
    unsigned int dw = sys->output.status_word_dw;

    if (dw & STATUS_STATE_FAILURE) {
        sys->output.cas_msgs[n++] = "CAS: CAB PRESS FAIL";
    } else if (dw & STATUS_STATE_DEGRADED) {
        sys->output.cas_msgs[n++] = "CAS: CAB PRESS DEGRADED";
    }
    if ((dw & STATUS_VALVE_STUCK) && n < CAS_MAX_MSGS) {
        sys->output.cas_msgs[n++] = "CAS: OUTFLOW VLV STUCK";
    }
    if ((dw & STATUS_LEAK_ACTIVE) && n < CAS_MAX_MSGS) {
        sys->output.cas_msgs[n++] = "CAS: CAB LEAK";
    }
    if (((dw & STATUS_SENSOR_1_FAILED) || (dw & STATUS_SENSOR_2_FAILED)) &&
        n < CAS_MAX_MSGS) {
        sys->output.cas_msgs[n++] = "CAS: CAB PRESS SENS";
    }

    sys->output.cas_count = n;
}

/* -----------------------------------------------------------------------------
 * Защёлкивание первого отказа через библиотечную функцию sard_latch.
 *
 * Идея: для диагностики важно знать первоначальную причину входа в нештатный
 * режим. Текущий DW может "обрасти" дополнительными отказами по ходу
 * деградации, а защёлкнутый снимок зафиксирует именно первый отказ.
 * --------------------------------------------------------------------------- */
static void latch_first_fault(System *sys)
{
    const unsigned int FAULT_MASK =
        STATUS_CHANNEL_A_FAILED | STATUS_CHANNEL_B_FAILED |
        STATUS_SENSOR_1_FAILED  | STATUS_SENSOR_2_FAILED  |
        STATUS_VALVE_STUCK      | STATUS_STATE_FAILURE;

    unsigned int current_fault = sys->output.status_word_dw & FAULT_MASK;
    /* Защёлкиваем только при первом появлении отказа (раньше защёлка пуста). */
    int first_fault = (sys->output.latched_fault_dw == 0u) && (current_fault != 0u);

    /* Используем библиотечную защёлку (через double для совместимости с API). */
    sys->output.latched_fault_dw = (unsigned int)sard_latch(
        (double)sys->output.latched_fault_dw,
        (double)current_fault,
        first_fault);
}

/* -----------------------------------------------------------------------------
 * Формирование внешнего выхода: давление, ARINC-слова, CAS-сообщения,
 * защёлкнутый снимок первого отказа.
 * --------------------------------------------------------------------------- */
void sard_update_output(System *sys)
{
    int pressure_hpa;

    sys->output.cabin_pressure_pa = sys->cabin_pressure;
    sys->output.valve_opening = sys->valve.opening;
    sys->output.inlet_flow = sys->inlet_flow;
    sys->output.total_outflow = sys->total_outflow;
    sys->output.dPdt = sys->dPdt;

    /* ARINC-429 Word BNR — числовое давление с весом LSB ≈ 3.66 Па. */
    sys->output.bnr_cabin_pressure = sard_encode_bnr(
        sys->cabin_pressure, BNR_SCALE_PRESSURE, BNR_RESOLUTION_BITS);

    /* ARINC-429 Word BCD — давление в гПа для табло (5 десятичных цифр). */
    pressure_hpa = (int)(sys->cabin_pressure / 100.0);
    sys->output.bcd_cabin_pressure = sard_encode_bcd(pressure_hpa, BCD_DIGITS);

    update_cas_messages(sys);
    latch_first_fault(sys);
}

/* -----------------------------------------------------------------------------
 * Один такт симуляции — полный цикл всех подсистем.
 * --------------------------------------------------------------------------- */
void sard_simulate_one_step(System *sys)
{
    sard_apply_input(sys);
    sard_cu_step(sys);
    sard_physics_step(sys);
    sard_update_bus(sys);
    sard_update_system_state(sys);
    sard_update_output(sys);

    /* В отказе клапан удерживается в безопасной позиции. */
    if (sys->state == SYS_FAILURE) {
        sys->valve.command = VALVE_SAFE_OPENING;
        sys->bus.valve_command_norm = VALVE_SAFE_OPENING;
    }
}

/* -----------------------------------------------------------------------------
 * Блок телеметрии: STEPS_PER_MENU_ACTION тактов (=2с модельного времени)
 * с выводом строки телеметрии каждые STEPS_PER_TELEMETRY_LINE тактов.
 * Между строками — реальная задержка для удобства чтения с экрана.
 * --------------------------------------------------------------------------- */
void sard_run_telemetry_block(System *sys)
{
    int line;
    int step;

    for (line = 0; line < TELEMETRY_LINES_PER_BLOCK; line++) {
        for (step = 0; step < STEPS_PER_TELEMETRY_LINE; step++) {
            sard_simulate_one_step(sys);
        }

        sard_print_telemetry_line(sys);
        sard_log_line(sys);
        sard_delay_ms(TELEMETRY_DELAY_MS);
    }
}
