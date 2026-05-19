/* =============================================================================
 * sard_cu.c — Controller Unit (контроллер) САРД.
 *
 * Реализует "мозг" системы:
 *   - конечный автомат состояний (INIT/NORMAL/DEGRADED/FAILURE) с явными
 *     переходами и логированием;
 *   - двухканальный ПИ-регулятор (резервирование A/B);
 *   - чтение входов от пульта и применение их в логике CU;
 *   - формирование команды положения клапана.
 *
 * Принципы:
 *   - CU работает с сигналами (напряжения от датчиков, нормированные команды
 *     клапану) — не с физическими величинами напрямую (требование п.3.2);
 *   - команды пульта проходят через входную шину Input_t (требование п.3.7);
 *   - выход из FAILURE — только по сигналу Reset (требование п.3.8).
 * ============================================================================= */

#include "sard_defs.h"

#include <stdio.h>

/* -----------------------------------------------------------------------------
 * Проверка валидности сигнала с датчика.
 * "Обрыв" = напряжение слишком близко к 0В (порог SENSOR_VOLTAGE_VALID_MIN).
 * --------------------------------------------------------------------------- */
static int sensor_voltage_valid(double voltage)
{
    return voltage > SENSOR_VOLTAGE_VALID_MIN;
}

/* -----------------------------------------------------------------------------
 * Формирование слова состояния DW (ARINC-429 Word DW).
 * Биты определены в sard_defs.h (STATUS_*). Вызывается один раз в конце шага
 * CU — после того, как все решения приняты.
 * --------------------------------------------------------------------------- */
static void update_status_word(System *sys)
{
    unsigned int word = 0u;

    if (sys->channel_a.failed)                              word |= STATUS_CHANNEL_A_FAILED;
    if (sys->channel_b.failed)                              word |= STATUS_CHANNEL_B_FAILED;
    if (!sensor_voltage_valid(sys->bus.sensor1_voltage))    word |= STATUS_SENSOR_1_FAILED;
    if (!sensor_voltage_valid(sys->bus.sensor2_voltage))    word |= STATUS_SENSOR_2_FAILED;
    if (sys->valve.stuck)                                   word |= STATUS_VALVE_STUCK;
    if (sys->leak_flow > 0.0)                               word |= STATUS_LEAK_ACTIVE;
    if (sys->state == SYS_DEGRADED)                         word |= STATUS_STATE_DEGRADED;
    if (sys->state == SYS_FAILURE)                          word |= STATUS_STATE_FAILURE;
    if (sys->active_channel == ACTIVE_CHANNEL_A)            word |= STATUS_ACTIVE_A;
    if (sys->active_channel == ACTIVE_CHANNEL_B)            word |= STATUS_ACTIVE_B;

    sys->output.status_word_dw = word;
}

/* -----------------------------------------------------------------------------
 * Чтение измеренного давления из шины Bus_t.
 *
 * CU получает с шины ТОЛЬКО напряжения датчиков и сам преобразует их в Па
 * через sard_pressure_from_voltage. Это требование п.3.2: контроллер работает
 * с сигналами, физика — с "железом".
 *
 * Возвращает 1 если хотя бы один датчик валиден, 0 если оба в обрыве.
 * При наличии обоих — среднее (мажоритарный отказ-устойчивый алгоритм).
 * --------------------------------------------------------------------------- */
static int read_measured_pressure(const System *sys, double *pressure)
{
    int v1 = sensor_voltage_valid(sys->bus.sensor1_voltage);
    int v2 = sensor_voltage_valid(sys->bus.sensor2_voltage);
    double p1 = sard_pressure_from_voltage(sys->bus.sensor1_voltage);
    double p2 = sard_pressure_from_voltage(sys->bus.sensor2_voltage);

    if (v1 && v2) { *pressure = (p1 + p2) / 2.0; return 1; }
    if (v1)       { *pressure = p1;              return 1; }
    if (v2)       { *pressure = p2;              return 1; }

    *pressure = 0.0;
    return 0;
}

/* -----------------------------------------------------------------------------
 * Выбор активного канала.
 * Приоритет: A → B → NONE. Канал — это контекст ПИ-регулятора (свой интеграл).
 * --------------------------------------------------------------------------- */
static void choose_active_channel(System *sys)
{
    if (!sys->channel_a.failed) {
        sys->active_channel = ACTIVE_CHANNEL_A;
    } else if (!sys->channel_b.failed) {
        sys->active_channel = ACTIVE_CHANNEL_B;
    } else {
        sys->active_channel = ACTIVE_NONE;
    }
}

/* -----------------------------------------------------------------------------
 * Инициализация всей модели.
 * Вызывается на старте и при подаче сигнала Reset.
 * --------------------------------------------------------------------------- */
void sard_init_system(System *sys)
{
    int i;

    sys->state = SYS_INIT;
    sys->prev_state = SYS_INIT;
    sys->engine_mode = ENGINE_OFF;       /* старт на земле, двигатель не работает */
    sys->active_channel = ACTIVE_NONE;

    sys->time_s = 0.0;
    sys->altitude_m       = ALTITUDE_GROUND_M;   /* старт на земле */
    sys->cabin_pressure   = DEFAULT_CABIN_PRESSURE_PA;
    sys->ambient_pressure = P_AMBIENT_GROUND_PA;
    sys->target_pressure  = DEFAULT_TARGET_PRESSURE_PA;

    sys->inlet_flow    = 0.0;
    sys->valve_outflow = 0.0;
    sys->total_outflow = 0.0;
    sys->leak_flow     = LEAK_NONE;
    sys->dPdt          = 0.0;
    sys->power_on      = 1;

    /* Клапан в среднем положении. */
    sys->valve.opening = VALVE_BASE_OPENING;
    sys->valve.command = VALVE_BASE_OPENING;
    sys->valve.stuck   = 0;

    /* Датчики под питанием, исправны, буфер истории — нули. */
    sys->sensor1.powered = 1;
    sys->sensor1.hardware_failed = 0;
    sys->sensor1.voltage = 0.0;
    sys->sensor2.powered = 1;
    sys->sensor2.hardware_failed = 0;
    sys->sensor2.voltage = 0.0;
    for (i = 0; i < SENSOR_HISTORY_LEN; i++) {
        sys->sensor1.history[i] = 0.0;
        sys->sensor2.history[i] = 0.0;
    }

    /* Каналы регулятора. */
    sys->channel_a.failed = 0;
    sys->channel_a.integral = 0.0;
    sys->channel_a.command = VALVE_BASE_OPENING;
    sys->channel_b.failed = 0;
    sys->channel_b.integral = 0.0;
    sys->channel_b.command = VALVE_BASE_OPENING;

    /* Входная шина — нейтральные значения. */
    sys->input.engine_mode = ENGINE_OFF;
    sys->input.power_on = 1;
    sys->input.panel_target_pressure = DEFAULT_TARGET_PRESSURE_PA;
    sys->input.panel_reset = 0;
    sys->input.panel_fail_channel_a = 0;
    sys->input.panel_fail_channel_b = 0;
    sys->input.panel_fail_sensor_1 = 0;
    sys->input.panel_fail_sensor_2 = 0;
    sys->input.panel_fail_valve_stuck = 0;
    sys->input.panel_leak_mode = 0;
    sys->input.panel_engine_request = -1;

    /* Внутренняя шина. */
    sys->bus.sensor1_voltage = 0.0;
    sys->bus.sensor2_voltage = 0.0;
    sys->bus.valve_command_norm = VALVE_BASE_OPENING;
    sys->bus.valve_stuck_flag = 0;
    sys->bus.sensor1_powered = 1;
    sys->bus.sensor2_powered = 1;

    /* Выходная шина. */
    sys->output.cabin_pressure_pa = 0.0;
    sys->output.valve_opening = 0.0;
    sys->output.inlet_flow = 0.0;
    sys->output.total_outflow = 0.0;
    sys->output.dPdt = 0.0;
    sys->output.bnr_cabin_pressure = 0u;
    sys->output.bcd_cabin_pressure = 0u;
    sys->output.status_word_dw = 0u;
    sys->output.latched_fault_dw = 0u;
    sys->output.cas_count = 0;
    for (i = 0; i < CAS_MAX_MSGS; i++) {
        sys->output.cas_msgs[i] = 0;
    }

    /* Прогреть буферы задержки датчиков: после SENSOR_HISTORY_LEN вызовов
       вся история заполнится текущим значением, и delay_signal начнёт
       возвращать корректные напряжения с первого же такта симуляции.
       Без этого CU увидел бы 0В на выходе датчиков и упал в ложный FAILURE. */
    for (i = 0; i < SENSOR_HISTORY_LEN; i++) {
        sard_update_pressure_sensor(&sys->sensor1, sys->cabin_pressure);
        sard_update_pressure_sensor(&sys->sensor2, sys->cabin_pressure);
    }
    sard_update_bus(sys);
    sys->state = SYS_NORMAL;
    sys->prev_state = SYS_NORMAL;
}

void sard_reset_system(System *sys)
{
    sard_init_system(sys);
}

/* -----------------------------------------------------------------------------
 * Применение входных сигналов к системе.
 *
 * Все команды от пульта приходят сюда через структуру Input_t. CU "принимает
 * решения": валидирует диапазоны, обрабатывает Reset, инжектирует отказы.
 * Это исполнение требования п.3.7 — команды пульта проходят через логику CU.
 * --------------------------------------------------------------------------- */
void sard_apply_input(System *sys)
{
    Input_t *in = &sys->input;

    /* Питание от смежной системы Электропитание. */
    sys->power_on = in->power_on;

    /* Reset — специальный сигнал на входе (требование п.3.8).
       Имеет наивысший приоритет — выполняется и выходим. */
    if (in->panel_reset) {
        sard_reset_system(sys);
        sys->input.panel_reset = 0;
        return;
    }

    /* Целевое давление с пульта (с валидацией диапазона). */
    if (in->panel_target_pressure >= TARGET_PRESSURE_MIN_PA &&
        in->panel_target_pressure <= TARGET_PRESSURE_MAX_PA) {
        sys->target_pressure = in->panel_target_pressure;
    }

    /* Запрос смены режима двигателя. */
    if (in->panel_engine_request >= 0 && in->panel_engine_request <= 2) {
        sys->engine_mode = (EngineMode)in->panel_engine_request;
        sys->input.panel_engine_request = -1;
    }

    /* Инжекция отказов (одноразовые команды — сбрасываются после применения). */
    if (in->panel_fail_channel_a)   { sys->channel_a.failed = 1;     sys->input.panel_fail_channel_a = 0; }
    if (in->panel_fail_channel_b)   { sys->channel_b.failed = 1;     sys->input.panel_fail_channel_b = 0; }
    if (in->panel_fail_sensor_1)    { sys->sensor1.hardware_failed = 1; sys->input.panel_fail_sensor_1 = 0; }
    if (in->panel_fail_sensor_2)    { sys->sensor2.hardware_failed = 1; sys->input.panel_fail_sensor_2 = 0; }
    if (in->panel_fail_valve_stuck) { sys->valve.stuck = 1;          sys->input.panel_fail_valve_stuck = 0; }

    /* Команда уровня утечки. */
    if (in->panel_leak_mode == 0) sys->leak_flow = LEAK_NONE;
    else if (in->panel_leak_mode == 1) sys->leak_flow = LEAK_SMALL;
    else if (in->panel_leak_mode == 2) sys->leak_flow = LEAK_LARGE;
}

/* -----------------------------------------------------------------------------
 * Конечный автомат состояний.
 *
 * Вычисляет новое состояние по текущим условиям и логирует переход в stdout,
 * если состояние изменилось. Логика переходов:
 *   FAILURE — латчится (выход только по Reset);
 *   FAILURE условия — нет питания / клапан застрял / нет каналов / нет
 *                     датчиков / давление вне безопасных границ;
 *   DEGRADED — один датчик ИЛИ один канал отказал;
 *   NORMAL  — всё исправно.
 * --------------------------------------------------------------------------- */
static const char *fsm_reason(const System *sys)
{
    if (!sys->power_on)                          return "power off";
    if (sys->valve.stuck)                        return "valve stuck";
    if (sys->cabin_pressure < P_MIN_SAFE_PA)     return "pressure too low";
    if (sys->cabin_pressure > P_MAX_SAFE_PA)     return "pressure too high";
    if (sys->channel_a.failed && sys->channel_b.failed)         return "both channels failed";
    if (!sensor_voltage_valid(sys->bus.sensor1_voltage) &&
        !sensor_voltage_valid(sys->bus.sensor2_voltage))         return "both sensors lost";
    if (sys->channel_a.failed || sys->channel_b.failed)         return "channel failure";
    if (!sensor_voltage_valid(sys->bus.sensor1_voltage) ||
        !sensor_voltage_valid(sys->bus.sensor2_voltage))         return "sensor failure";
    return "ok";
}

static void log_fsm_transition(const System *sys)
{
    printf("[FSM] t=%6.2fs : %s -> %s (%s)\n",
           sys->time_s,
           sard_state_name(sys->prev_state),
           sard_state_name(sys->state),
           fsm_reason(sys));
}

void sard_update_system_state(System *sys)
{
    int sensor_count = 0;
    int channel_count = 0;
    SystemState old_state = sys->state;

    if (sensor_voltage_valid(sys->bus.sensor1_voltage)) sensor_count++;
    if (sensor_voltage_valid(sys->bus.sensor2_voltage)) sensor_count++;
    if (!sys->channel_a.failed) channel_count++;
    if (!sys->channel_b.failed) channel_count++;

    choose_active_channel(sys);

    /* FAILURE латчится — выход только по Reset. */
    if (sys->state == SYS_FAILURE) {
        sys->active_channel = ACTIVE_NONE;
        return;
    }

    /* Условия отказа. */
    if (!sys->power_on ||
        sys->valve.stuck ||
        sensor_count == 0 ||
        channel_count == 0 ||
        sys->cabin_pressure < P_MIN_SAFE_PA ||
        sys->cabin_pressure > P_MAX_SAFE_PA) {
        sys->state = SYS_FAILURE;
        sys->active_channel = ACTIVE_NONE;
    } else if (sensor_count < 2 || channel_count < 2) {
        sys->state = SYS_DEGRADED;
    } else {
        sys->state = SYS_NORMAL;
    }

    /* Логировать переход только при реальном изменении состояния. */
    if (sys->state != old_state) {
        sys->prev_state = old_state;
        log_fsm_transition(sys);
    }
}

/* -----------------------------------------------------------------------------
 * Один такт работы контроллера (ПИ-регулятор с нормированной ошибкой).
 *
 * Ошибка давления нормирована делением на PRESSURE_NORMALIZE (≈1 атм) —
 * благодаря этому коэффициенты регулятора имеют читаемый порядок (KP≈3.5,
 * KI≈0.15), а не 10^-5/10^-6.
 *
 * Единственная точка выхода — все ветви приводят к одному вызову
 * update_status_word в конце.
 * --------------------------------------------------------------------------- */
void sard_cu_step(System *sys)
{
    CU_Channel_t *active = 0;
    double measured_pressure = 0.0;
    double err_norm;
    double command;
    int can_control;

    sard_update_system_state(sys);

    /* По умолчанию — управление возможно. */
    can_control = 1;

    if (sys->state == SYS_FAILURE) {
        can_control = 0;
    } else if (!read_measured_pressure(sys, &measured_pressure)) {
        /* Оба датчика в обрыве — переход в FAILURE. */
        sys->state = SYS_FAILURE;
        sys->active_channel = ACTIVE_NONE;
        can_control = 0;
    } else if (sys->active_channel == ACTIVE_CHANNEL_A) {
        active = &sys->channel_a;
    } else if (sys->active_channel == ACTIVE_CHANNEL_B) {
        active = &sys->channel_b;
    } else {
        sys->state = SYS_FAILURE;
        can_control = 0;
    }

    if (!can_control || active == 0) {
        /* Безопасная позиция клапана при отказе. */
        sys->bus.valve_command_norm = VALVE_SAFE_OPENING;
        sys->valve.command = VALVE_SAFE_OPENING;
    } else {
        /* Нормированная ошибка: безразмерная доля от ≈1 атм. */
        err_norm = (measured_pressure - sys->target_pressure) / PRESSURE_NORMALIZE;

        /* Интегральная составляющая с насыщением (anti-windup). */
        active->integral = sard_integral(active->integral, err_norm, DT,
                                         INTEGRAL_MIN_NORM, INTEGRAL_MAX_NORM);

        /* ПИ-формула: команда = база + KP·err + KI·∫err. */
        command = VALVE_BASE_OPENING + KP_NORM * err_norm + KI_NORM * active->integral;
        command = sard_clamp(command, 0.0, 1.0);

        active->command = command;
        sys->bus.valve_command_norm = command;
        sys->valve.command = command;
    }

    /* Единственный вызов update_status_word за шаг. */
    update_status_word(sys);
}
