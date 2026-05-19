/* =============================================================================
 * sard_phys.c — модель физики и "железа" САРД.
 *
 * Отвечает за всё, что связано с физическими процессами и аппаратурой:
 *   - расход воздуха в кабину от системы СКВ (зависит от режима двигателя);
 *   - давление за бортом (зависит от режима полёта);
 *   - истечение воздуха через выпускной клапан (формула на основе Бернулли);
 *   - утечки кабины;
 *   - динамика клапана (rate-limited движение к команде, blocking при stuck);
 *   - эволюция давления в кабине (уравнение состояния идеального газа);
 *   - модель датчиков давления с задержкой и зависимостью от питания.
 *
 * Физика работает с "железом" — расходами (кг/с), давлениями (Па),
 * положениями (0..1). Контроллер (sard_cu.c) работает с сигналами — это
 * принципиальное разделение по требованию задания.
 * ============================================================================= */

#include "sard_defs.h"

/* -----------------------------------------------------------------------------
 * Двигательная установка (смежная система).
 * Возвращает массовый расход воздуха от СКВ в кабину, кг/с.
 * Это вход для САРД от двигателей: чем больше тяга, тем больше отбор воздуха.
 * --------------------------------------------------------------------------- */
double sard_get_inlet_flow(EngineMode mode)
{
    switch (mode) {
    case ENGINE_OFF:
        return 0.00;
    case ENGINE_TAKEOFF:
        return 0.65;  /* максимальный отбор воздуха */
    case ENGINE_FLIGHT:
        return 0.55;  /* крейсерский отбор */
    default:
        return 0.00;
    }
}

/* -----------------------------------------------------------------------------
 * Давление за бортом, Па — как функция текущей высоты.
 *
 * Линейная аппроксимация: каждый метр подъёма ≈ 11 Па падения давления.
 * Эта оценка справедлива на малых высотах (где плотность воздуха близка к
 * наземной). На больших высотах реальная зависимость нелинейная (плотность
 * падает экспоненциально), поэтому ограничиваем минимум значением
 * P_AMBIENT_FLIGHT_PA — давлением на крейсерской высоте 11 км.
 * --------------------------------------------------------------------------- */
double sard_compute_ambient_pressure(double altitude_m)
{
    double p = P_AMBIENT_GROUND_PA - PRESSURE_PER_METER * altitude_m;
    if (p < P_AMBIENT_FLIGHT_PA) {
        p = P_AMBIENT_FLIGHT_PA;
    }
    return p;
}

/* -----------------------------------------------------------------------------
 * Обновление высоты в зависимости от режима двигателя.
 *
 *   OFF     → самолёт на земле, h = 0;
 *   TAKEOFF → набор высоты с вертикальной скоростью CLIMB_RATE_MPS,
 *             ограниченный сверху крейсерским потолком;
 *   FLIGHT  → крейсерский полёт на ALTITUDE_CRUISE_M.
 * --------------------------------------------------------------------------- */
void sard_update_altitude(System *sys)
{
    switch (sys->engine_mode) {
    case ENGINE_OFF:
        sys->altitude_m = ALTITUDE_GROUND_M;
        break;
    case ENGINE_TAKEOFF:
        sys->altitude_m += CLIMB_RATE_MPS * DT;
        if (sys->altitude_m > ALTITUDE_CRUISE_M) {
            sys->altitude_m = ALTITUDE_CRUISE_M;
        }
        break;
    case ENGINE_FLIGHT:
        sys->altitude_m = ALTITUDE_CRUISE_M;
        break;
    }
}

/* -----------------------------------------------------------------------------
 * Характеристика выпускного клапана (доля макс. пропускной способности).
 *
 * Реальный клапан имеет нелинейную зависимость пропускной способности от
 * положения шторки: малое открытие даёт мало расхода, основной диапазон
 * приходится на средние и большие открытия. Реализовано таблично через
 * sard_interpolate (демонстрация использования библиотечной функции).
 * --------------------------------------------------------------------------- */
static const double VALVE_CHAR_X[VALVE_CHAR_N] = { 0.00, 0.25, 0.50, 0.75, 1.00 };
static const double VALVE_CHAR_K[VALVE_CHAR_N] = { 0.00, 0.15, 0.45, 0.80, 1.00 };

static double valve_characteristic(double opening)
{
    return sard_interpolate(VALVE_CHAR_X, VALVE_CHAR_K, VALVE_CHAR_N, opening);
}

/* -----------------------------------------------------------------------------
 * Расход через выпускной клапан, кг/с.
 *
 * Модель основана на упрощённой формуле Бернулли: скорость истечения
 * пропорциональна корню из перепада давлений. Расход = площадь × скорость.
 * Площадь определяется характеристикой клапана valve_characteristic().
 * Обратный поток (P_кабины < P_бортовое) не моделируется.
 * --------------------------------------------------------------------------- */
double sard_compute_outflow(double cabin_pressure, double ambient_pressure,
                            double valve_opening)
{
    double pressure_factor;
    double m_out;
    double pressure_delta;
    double k;

    valve_opening = sard_clamp(valve_opening, 0.0, 1.0);

    if (cabin_pressure > ambient_pressure) {
        pressure_delta = cabin_pressure - ambient_pressure;
        pressure_factor = sard_sqrt_newton(pressure_delta / OUTFLOW_PRESSURE_SCALE_PA);
        k = valve_characteristic(valve_opening);
        m_out = k * OUTFLOW_MAX_KG_S * pressure_factor;
    } else {
        m_out = 0.0;
    }

    return sard_clamp(m_out, 0.0, OUTFLOW_LIMIT_KG_S);
}

/* -----------------------------------------------------------------------------
 * Суммарный расход на выходе: клапан + утечка кабины.
 * --------------------------------------------------------------------------- */
double sard_compute_total_outflow(double cabin_pressure, double ambient_pressure,
                                  double valve_opening, double leak_flow)
{
    double valve_flow;

    valve_flow = sard_compute_outflow(cabin_pressure, ambient_pressure,
                                      valve_opening);
    leak_flow = sard_clamp(leak_flow, LEAK_NONE, LEAK_LARGE);

    return valve_flow + leak_flow;
}

/* -----------------------------------------------------------------------------
 * Производная давления, Па/с.
 *
 * Уравнение состояния идеального газа для постоянного объёма и температуры:
 *     dP/dt = (R·T / V) · (m_in − m_out)
 * где R — газовая постоянная воздуха, T — температура кабины, V — объём.
 * --------------------------------------------------------------------------- */
double sard_get_pressure_rate(double m_in, double m_out)
{
    return (R_AIR * CABIN_TEMP_K / CABIN_VOLUME_M3) * (m_in - m_out);
}

/* -----------------------------------------------------------------------------
 * Шаг эволюции давления методом Эйлера. P_new = P + dP/dt · DT.
 * Ограничено физическими пределами модели.
 * --------------------------------------------------------------------------- */
double sard_update_pressure(double pressure_pa, double m_in, double m_out)
{
    double new_pressure;

    new_pressure = pressure_pa + sard_get_pressure_rate(m_in, m_out) * DT;
    return sard_clamp(new_pressure, MODEL_PRESSURE_MIN_PA, MODEL_PRESSURE_MAX_PA);
}

/* -----------------------------------------------------------------------------
 * Динамика выпускного клапана.
 *   - При stuck=1 — клапан физически заклинило, не движется;
 *   - Иначе — двигается к команде с ограничением скорости (rate limit).
 * --------------------------------------------------------------------------- */
void sard_update_valve(Valve *valve)
{
    double max_step;

    valve->command = sard_clamp(valve->command, 0.0, 1.0);
    valve->opening = sard_clamp(valve->opening, 0.0, 1.0);

    if (valve->stuck) {
        return;  /* физическая блокировка — положение зафиксировано */
    }

    max_step = VALVE_RATE_LIMIT * DT;
    valve->opening = sard_rate_limit(valve->opening, valve->command, max_step);
    valve->opening = sard_clamp(valve->opening, 0.0, 1.0);
}

/* -----------------------------------------------------------------------------
 * Модель датчика давления.
 *
 * Особенности:
 *   1. При потере питания или аппаратном отказе датчик выдаёт 0В («Обрыв»)
 *      — это требование задания п.3.6.
 *   2. Реализована имитация транспортной задержки: текущее измерение пишется
 *      в кольцевой буфер, а на выход идёт значение из буфера, отстающее на
 *      SENSOR_DELAY_TICKS тактов. Используется sard_delay_signal из библиотеки.
 *      Это моделирует типичный лаг проводки и АЦП в реальных датчиках.
 * --------------------------------------------------------------------------- */
void sard_update_pressure_sensor(PressureSensor *sensor, double pressure_pa)
{
    double limited_pressure;
    double raw_voltage;
    int i;

    if (sensor->hardware_failed || !sensor->powered) {
        sensor->voltage = SENSOR_VOLTAGE_OPEN_CIRCUIT;
        /* Сбросить буфер истории, чтобы после восстановления питания
           датчик не отдавал устаревшие измерения. */
        for (i = 0; i < SENSOR_HISTORY_LEN; i++) {
            sensor->history[i] = 0.0;
        }
        return;
    }

    /* Текущее (сырое) измерение в Вольтах. */
    limited_pressure = sard_clamp(pressure_pa, 0.0, SENSOR_MAX_PRESSURE_PA);
    raw_voltage = limited_pressure / SENSOR_MAX_PRESSURE_PA * SENSOR_MAX_VOLTAGE;

    /* Сдвинуть историю влево, новое измерение — в конец. */
    for (i = 0; i < SENSOR_HISTORY_LEN - 1; i++) {
        sensor->history[i] = sensor->history[i + 1];
    }
    sensor->history[SENSOR_HISTORY_LEN - 1] = raw_voltage;

    /* На выход — задержанное значение через библиотечную функцию. */
    sensor->voltage = sard_delay_signal(sensor->history,
                                        SENSOR_HISTORY_LEN,
                                        SENSOR_DELAY_TICKS);
}

/* -----------------------------------------------------------------------------
 * Обратное преобразование: напряжение → давление.
 * Эту функцию вызывает контроллер для интерпретации сигнала с шины Bus_t.
 * --------------------------------------------------------------------------- */
double sard_pressure_from_voltage(double voltage)
{
    voltage = sard_clamp(voltage, 0.0, SENSOR_MAX_VOLTAGE);
    return voltage / SENSOR_MAX_VOLTAGE * SENSOR_MAX_PRESSURE_PA;
}

/* -----------------------------------------------------------------------------
 * Шаг физики целиком: клапан → расходы → давление → датчики → время.
 * --------------------------------------------------------------------------- */
void sard_physics_step(System *sys)
{
    /* 1) Двигаем клапан к новой команде (rate-limited). */
    sard_update_valve(&sys->valve);

    /* 2) Обновляем высоту и давление за бортом, считаем расходы. */
    sard_update_altitude(sys);
    sys->ambient_pressure = sard_compute_ambient_pressure(sys->altitude_m);
    sys->inlet_flow       = sard_get_inlet_flow(sys->engine_mode);
    sys->valve_outflow    = sard_compute_outflow(sys->cabin_pressure,
                                                 sys->ambient_pressure,
                                                 sys->valve.opening);
    sys->total_outflow    = sard_compute_total_outflow(sys->cabin_pressure,
                                                       sys->ambient_pressure,
                                                       sys->valve.opening,
                                                       sys->leak_flow);

    /* 3) Эволюция давления. */
    sys->dPdt = sard_get_pressure_rate(sys->inlet_flow, sys->total_outflow);
    sys->cabin_pressure = sard_update_pressure(sys->cabin_pressure,
                                               sys->inlet_flow,
                                               sys->total_outflow);

    /* 4) Продвинуть модельное время. */
    sys->time_s += DT;

    /* 5) Обновить датчики (питание + новое измерение). */
    sys->sensor1.powered = sys->power_on;
    sys->sensor2.powered = sys->power_on;
    sard_update_pressure_sensor(&sys->sensor1, sys->cabin_pressure);
    sard_update_pressure_sensor(&sys->sensor2, sys->cabin_pressure);
}
