#ifndef SARD_DEFS_H
#define SARD_DEFS_H

/* =============================================================================
 * САРД — Система Автоматического Регулирования Давления (учебная модель)
 *
 * Назначение: математическая модель самолётной системы, поддерживающая заданное
 * давление в гермокабине через выпускной клапан. Реализованы:
 *   - двухканальный контроллер (резервирование);
 *   - конечный автомат состояний (INIT/NORMAL/DEGRADED/FAILURE);
 *   - модель физики (расход СКВ, выпускной клапан, утечки, динамика давления);
 *   - модель двух датчиков давления с зависимостью от питания;
 *   - команды от пульта проходят через входную шину и логику CU;
 *   - ARINC-429 (BNR, BCD, DW) и CAS-сообщения.
 *
 * Этот файл содержит:
 *   - объявления структур данных (Input_t, Bus_t, Output_t, CU_Channel_t, ...);
 *   - константы модели;
 *   - прототипы всех функций (по требованию задания).
 * ============================================================================= */

/* ===== Физические константы ===== */
#define R_AIR 287.05
#define CABIN_TEMP_K 297.0

/*
 * Учебное допущение: объём кабины SSJ100 оценён приближённо по открытым
 * габаритам кабины, точное значение объёма герметичной зоны в открытых
 * источниках не найдено.
 */
#define CABIN_VOLUME_M3 118.7

/* ===== Давления, Па ===== */
#define P_SEA_LEVEL_PA 101325.0
#define P_TARGET_GROUND_PA 101325.0
#define P_TARGET_FLIGHT_PA 80000.0
#define P_MIN_SAFE_PA 75000.0
#define P_MAX_SAFE_PA 105000.0
#define P_AMBIENT_GROUND_PA 101325.0
#define P_AMBIENT_FLIGHT_PA 18800.0     /* давление за бортом на крейсерской высоте */

/* ===== Модель высоты полёта =====
 * OFF      — самолёт на земле (h = 0);
 * TAKEOFF  — набор высоты с вертикальной скоростью 15 м/с;
 * FLIGHT   — крейсерский полёт на 11 км.
 *
 * Зависимость давления от высоты — линейная аппроксимация 11 Па/м
 * (справедлива на малых высотах; выше ~7.5 км ограничиваем минимумом
 * P_AMBIENT_FLIGHT_PA, чтобы давление не уходило в отрицательные значения).
 */
#define ALTITUDE_GROUND_M    0.0
#define ALTITUDE_CRUISE_M    11000.0
#define CLIMB_RATE_MPS       15.0
#define PRESSURE_PER_METER   11.0
#define DEFAULT_CABIN_PRESSURE_PA 101325.0
#define DEFAULT_TARGET_PRESSURE_PA 101325.0
#define TARGET_PRESSURE_MIN_PA 75000.0
#define TARGET_PRESSURE_MAX_PA 105000.0
#define MODEL_PRESSURE_MIN_PA 0.0
#define MODEL_PRESSURE_MAX_PA 120000.0

/* ===== Тайминг симуляции ===== */
#define DT 0.02
#define STEPS_PER_MENU_ACTION 100
#define TELEMETRY_LINES_PER_BLOCK 20
#define STEPS_PER_TELEMETRY_LINE (STEPS_PER_MENU_ACTION / TELEMETRY_LINES_PER_BLOCK)
#define TELEMETRY_DELAY_MS 60

/* ===== Выпускной клапан =====
 * Пропускная способность подобрана так, чтобы клапан мог выпустить весь
 * входящий расход СКВ при умеренном перепаде давлений (≈2-3 кПа) — это даёт
 * системе возможность регулировать давление в кабине на всех высотах,
 * включая фазу набора высоты.
 */
#define OUTFLOW_MAX_KG_S 2.0
#define OUTFLOW_LIMIT_KG_S 2.5
#define OUTFLOW_PRESSURE_SCALE_PA 20000.0
#define VALVE_RATE_LIMIT 0.25
#define VALVE_BASE_OPENING 0.50
#define VALVE_SAFE_OPENING 0.75

/* ===== Утечки кабины, кг/с ===== */
#define LEAK_NONE 0.0
#define LEAK_SMALL 0.10
#define LEAK_LARGE 0.40

/* ===== Датчик давления ===== */
#define SENSOR_MAX_PRESSURE_PA 110000.0
#define SENSOR_MAX_VOLTAGE 10.0
#define SENSOR_VOLTAGE_OPEN_CIRCUIT 0.0   /* "0В / Обрыв" при потере питания */
#define SENSOR_VOLTAGE_VALID_MIN 0.05      /* Граница распознавания обрыва */

/* ===== ПИ-регулятор =====
 *
 * Ошибка давления нормируется делением на PRESSURE_NORMALIZE, чтобы коэффициенты
 * KP/KI имели читаемый порядок (≈1), а не 10^-5. После нормировки ошибка
 * безразмерная (доля от 100 кПа), что упрощает понимание и настройку.
 */
#define PRESSURE_NORMALIZE 100000.0   /* масштаб давления (≈1 атм) */
#define KP_NORM 3.5                   /* пропорциональный коэф. */
#define KI_NORM 0.15                  /* интегральный коэф. */
#define INTEGRAL_MIN_NORM -5.0        /* насыщение интеграла (anti-windup) */
#define INTEGRAL_MAX_NORM  5.0

/* ===== Задержка датчика (имитация транспортного запаздывания) ===== */
#define SENSOR_DELAY_TICKS 2
#define SENSOR_HISTORY_LEN (SENSOR_DELAY_TICKS + 1)

/* ===== Характеристика выпускного клапана (нелинейность) =====
 * Реальный клапан открывается нелинейно: малое движение шторки в начале даёт
 * мало пропускной способности, основной диапазон расхода — на средних
 * открытиях. Моделируется табличной интерполяцией через sard_interpolate.
 */
#define VALVE_CHAR_N 5

/* ===== Цифровое слово состояния (DW), ARINC-429 ===== */
#define STATUS_CHANNEL_A_FAILED 0x0001u
#define STATUS_CHANNEL_B_FAILED 0x0002u
#define STATUS_SENSOR_1_FAILED  0x0004u
#define STATUS_SENSOR_2_FAILED  0x0008u
#define STATUS_VALVE_STUCK      0x0010u
#define STATUS_LEAK_ACTIVE      0x0020u
#define STATUS_STATE_DEGRADED   0x0040u
#define STATUS_STATE_FAILURE    0x0080u
#define STATUS_ACTIVE_A         0x0100u
#define STATUS_ACTIVE_B         0x0200u

/* ===== ARINC-429 BNR/BCD ===== */
#define BNR_SCALE_PRESSURE 120000.0
#define BNR_RESOLUTION_BITS 15
#define BCD_DIGITS 5

/* ===== CAS-сообщения (биты внутри DW и текстовые ===== */
#define CAS_MAX_MSGS 4

/* ===== Перечисления ===== */
typedef enum {
    ENGINE_OFF = 0,
    ENGINE_TAKEOFF,  /* взлётный режим (на земле, максимальная тяга) */
    ENGINE_FLIGHT    /* двигатель работает в полёте */
} EngineMode;

typedef enum {
    SYS_INIT = 0,
    SYS_NORMAL,
    SYS_DEGRADED,
    SYS_FAILURE
} SystemState;

typedef enum {
    ACTIVE_NONE = 0,
    ACTIVE_CHANNEL_A,
    ACTIVE_CHANNEL_B
} ActiveChannel;

/* ===== Аппаратные узлы ===== */
typedef struct {
    double opening;
    double command;
    int stuck;
} Valve;

typedef struct {
    int powered;                            /* признак подачи питания */
    int hardware_failed;                    /* аппаратный отказ датчика */
    double voltage;                         /* выход 0..10В (с задержкой). 0В = обрыв. */
    double history[SENSOR_HISTORY_LEN];     /* буфер измерений для имитации задержки */
} PressureSensor;

typedef struct {
    int failed;
    double integral;
    double command;     /* Нормированная команда положения клапана 0..1 */
} ControllerChannel;

typedef ControllerChannel CU_Channel_t;

/* ===== Шины данных по требованию п.2 ===== */

/* Внешние входы от смежных систем и пульта управления */
typedef struct {
    /* От двигательной установки */
    EngineMode engine_mode;
    /* От системы электропитания */
    int power_on;
    /* От пульта управления */
    double panel_target_pressure;
    int panel_reset;
    int panel_fail_channel_a;
    int panel_fail_channel_b;
    int panel_fail_sensor_1;
    int panel_fail_sensor_2;
    int panel_fail_valve_stuck;
    int panel_leak_mode;       /* 0=нет, 1=малая, 2=большая */
    int panel_engine_request;  /* (-1 не задан, иначе EngineMode) */
} Input_t;

/* Внутренняя шина CU<->Phys */
typedef struct {
    /* Phys -> CU: аналоговые сигналы датчиков (Вольты) */
    double sensor1_voltage;
    double sensor2_voltage;
    /* CU -> Phys: команда положения клапана (нормировано 0..1) */
    double valve_command_norm;
    /* Признаки исправности (дискретные сигналы) */
    int valve_stuck_flag;
    int sensor1_powered;
    int sensor2_powered;
} Bus_t;

/* Внешние выходы к смежным системам и индикации */
typedef struct {
    /* Расчётные значения для индикации/смежных систем */
    double cabin_pressure_pa;
    double valve_opening;
    double inlet_flow;
    double total_outflow;
    double dPdt;
    /* ARINC-429 */
    unsigned int bnr_cabin_pressure;   /* Word BNR — числовое давление */
    unsigned int bcd_cabin_pressure;   /* Word BCD — для табло индикации */
    unsigned int status_word_dw;       /* Word DW — флаги текущего состояния */
    unsigned int latched_fault_dw;     /* Word DW — защёлкнутая картина первого отказа */
    /* CAS-сообщения */
    int cas_count;
    const char *cas_msgs[CAS_MAX_MSGS];
} Output_t;

/* ===== Корневая структура модели =====
 * Содержит:
 *   - текущее физическое состояние (давление, расходы, время);
 *   - аппаратные узлы (клапан, датчики);
 *   - оба канала контроллера;
 *   - входную/внутреннюю/выходную шины данных.
 * Передаётся по указателю — глобальных переменных в проекте нет.
 */
typedef struct {
    SystemState state;
    SystemState prev_state;              /* для детектирования переходов FSM */
    EngineMode engine_mode;
    ActiveChannel active_channel;

    double time_s;
    double altitude_m;                   /* текущая высота полёта, м */
    double cabin_pressure;
    double ambient_pressure;
    double target_pressure;

    double inlet_flow;
    double valve_outflow;
    double total_outflow;
    double leak_flow;
    double dPdt;

    int power_on;

    Valve valve;
    PressureSensor sensor1;
    PressureSensor sensor2;
    CU_Channel_t channel_a;
    CU_Channel_t channel_b;

    Input_t input;
    Bus_t bus;
    Output_t output;
} System;

/* =========================================================================
 * Прототипы функций (по требованию: defs.h содержит прототипы функций)
 * ========================================================================= */

/* sard_lib.c */
double sard_clamp(double value, double min_value, double max_value);
double sard_abs(double value);
double sard_rate_limit(double current, double target, double max_delta);
double sard_lerp(double start, double end, double t);
double sard_sqrt_newton(double value);
void sard_delay_ms(unsigned int ms);
double sard_integral(double accumulator, double value, double dt,
                     double min_val, double max_val);
double sard_delay_signal(const double *buffer, int length, int delay_steps);
double sard_latch(double current, double new_value, int condition);
double sard_interpolate(const double *x_table, const double *y_table,
                        int table_size, double x);
unsigned int sard_encode_bnr(double value, double scale, int bits);
double sard_decode_bnr(unsigned int word, double scale, int bits);
unsigned int sard_encode_bcd(int value, int digits);
int sard_decode_bcd(unsigned int word, int digits);

/* sard_phys.c */
double sard_get_inlet_flow(EngineMode mode);
double sard_compute_ambient_pressure(double altitude_m);
void   sard_update_altitude(System *sys);
double sard_compute_outflow(double cabin_pressure, double ambient_pressure,
                            double valve_opening);
double sard_compute_total_outflow(double cabin_pressure, double ambient_pressure,
                                  double valve_opening, double leak_flow);
double sard_get_pressure_rate(double m_in, double m_out);
double sard_update_pressure(double pressure_pa, double m_in, double m_out);
void sard_update_valve(Valve *valve);
void sard_update_pressure_sensor(PressureSensor *sensor, double pressure_pa);
double sard_pressure_from_voltage(double voltage);
void sard_physics_step(System *sys);

/* sard_cu.c */
void sard_init_system(System *sys);
void sard_reset_system(System *sys);
void sard_apply_input(System *sys);
void sard_cu_step(System *sys);
void sard_update_system_state(System *sys);

/* sard_manager.c */
void sard_simulate_one_step(System *sys);
void sard_run_telemetry_block(System *sys);
void sard_update_bus(System *sys);
void sard_update_output(System *sys);

/* sard_inout.c */
void sard_print_header(void);
void sard_print_telemetry_line(const System *sys);
int sard_handle_command(System *sys);
void sard_open_log(const char *path);
void sard_close_log(void);
void sard_log_line(const System *sys);
const char *sard_state_name(SystemState state);

#endif
