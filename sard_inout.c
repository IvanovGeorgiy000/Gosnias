/* =============================================================================
 * sard_inout.c — интерфейс ввода-вывода САРД (пульт + логи).
 *
 * Отвечает за:
 *   - чтение команд с пульта управления (терминал) и запись их в Input_t;
 *   - вывод телеметрии на экран в человекочитаемом виде;
 *   - запись CSV-лога симуляции в файл (открывается в Excel);
 *   - вывод CAS-сообщений;
 *   - стартовый self-test библиотечных функций.
 *
 * Принцип: команды пульта НЕ модифицируют состояние напрямую — только
 * выставляют флаги/значения в Input_t. Решение принимает контроллер
 * (sard_apply_input в sard_cu.c).
 * ============================================================================= */

#include "sard_defs.h"

#include <stdio.h>

/* Дескриптор лог-файла. Скрыт внутри модуля — наружу не виден. */
static FILE *log_file = 0;

/* -----------------------------------------------------------------------------
 * Текстовые имена для перечислений (используются и в выводе, и в FSM-логе).
 * sard_state_name объявлена в defs.h — её зовёт sard_cu.c для логирования
 * переходов автомата.
 * --------------------------------------------------------------------------- */
const char *sard_state_name(SystemState state)
{
    switch (state) {
    case SYS_INIT:     return "INIT";
    case SYS_NORMAL:   return "NORMAL";
    case SYS_DEGRADED: return "DEGRADED";
    case SYS_FAILURE:  return "FAILURE";
    default:           return "UNKNOWN";
    }
}

static const char *engine_name(EngineMode mode)
{
    switch (mode) {
    case ENGINE_OFF:     return "OFF";
    case ENGINE_TAKEOFF: return "TAKEOFF";
    case ENGINE_FLIGHT:  return "FLIGHT";
    default:             return "UNKNOWN";
    }
}

static const char *active_channel_name(ActiveChannel channel)
{
    switch (channel) {
    case ACTIVE_CHANNEL_A: return "A";
    case ACTIVE_CHANNEL_B: return "B";
    case ACTIVE_NONE:
    default:               return "-";
    }
}

static const char *ok_failed_name(int failed)
{
    return failed ? "FAIL" : "OK";
}

/* "OPEN" = обрыв (датчик потерял питание или отказал). */
static const char *sensor_status_name(double voltage)
{
    return (voltage <= SENSOR_VOLTAGE_VALID_MIN) ? "OPEN" : "OK";
}

static const char *leak_name(double leak_flow)
{
    if (leak_flow >= LEAK_LARGE) return "LARGE";
    if (leak_flow >= LEAK_SMALL) return "SMALL";
    return "NONE";
}

static int read_line(char *buffer, int size)
{
    return (fgets(buffer, size, stdin) != NULL);
}

/* -----------------------------------------------------------------------------
 * Стартовая шапка — короткая справка по командам пульта.
 * --------------------------------------------------------------------------- */
void sard_print_header(void)
{
    printf("SARD - CABIN PRESSURE REGULATION SYSTEM (CPCS)\n\n");
    printf("Pult commands:\n");
    printf("Enter - continue simulation\n");
    printf("p     - set target pressure\n");
    printf("e     - change engine mode\n");
    printf("a     - fail channel A\n");
    printf("b     - fail channel B\n");
    printf("s     - fail sensor 1\n");
    printf("d     - fail sensor 2\n");
    printf("v     - stuck valve\n");
    printf("l     - cabin leak\n");
    printf("r     - reset (Reset signal to CU)\n");
    printf("q     - quit\n\n");
}

/* Вспомогательная печать активных CAS-сообщений. */
static void print_cas(const System *sys)
{
    int i;
    for (i = 0; i < sys->output.cas_count; i++) {
        printf("    >> %s\n", sys->output.cas_msgs[i]);
    }
}

/* -----------------------------------------------------------------------------
 * Одна строка телеметрии: время, состояние, давление, цель, открытие клапана,
 * расходы, активный канал, статусы каналов и датчиков с напряжением,
 * утечка, режим двигателя, слова ARINC-429 (DW/BNR/BCD).
 * --------------------------------------------------------------------------- */
void sard_print_telemetry_line(const System *sys)
{
    printf("t=%5.1fs | h=%5.0fm | %-8s | P_cab=%6.0f | P_amb=%6.0f | "
           "tgt=%6.0f | vlv=%5.1f%% | ch=%s | A=%s B=%s | S=%s,%s | "
           "eng=%-7s | leak=%-5s | DW=0x%03X\n",
           sys->time_s,
           sys->altitude_m,
           sard_state_name(sys->state),
           sys->cabin_pressure,
           sys->ambient_pressure,
           sys->target_pressure,
           sys->valve.opening * 100.0,
           active_channel_name(sys->active_channel),
           ok_failed_name(sys->channel_a.failed),
           ok_failed_name(sys->channel_b.failed),
           sensor_status_name(sys->bus.sensor1_voltage),
           sensor_status_name(sys->bus.sensor2_voltage),
           engine_name(sys->engine_mode),
           leak_name(sys->leak_flow),
           sys->output.status_word_dw);
    print_cas(sys);
}

/* -----------------------------------------------------------------------------
 * Лог-файл (CSV с разделителем ';' — корректно открывается в Excel).
 * Открывается в начале работы, закрывается на выходе.
 * --------------------------------------------------------------------------- */
void sard_open_log(const char *path)
{
    log_file = fopen(path, "w");
    if (log_file != 0) {
        fprintf(log_file, "time_s;altitude_m;state;P_cab_pa;P_amb_pa;target_pa;valve_pct;"
                          "in_kg_s;out_kg_s;ch;A;B;S1_V;S2_V;leak;engine;DW;BNR;BCD;LatchedFault\n");
    }
}

void sard_close_log(void)
{
    if (log_file != 0) {
        fclose(log_file);
        log_file = 0;
    }
}

void sard_log_line(const System *sys)
{
    if (log_file == 0) return;
    fprintf(log_file,
            "%.2f;%.0f;%s;%.0f;%.0f;%.0f;%.1f;%.2f;%.2f;%s;%s;%s;%.2f;%.2f;%s;%s;0x%03X;0x%05X;0x%05X;0x%03X\n",
            sys->time_s,
            sys->altitude_m,
            sard_state_name(sys->state),
            sys->cabin_pressure,
            sys->ambient_pressure,
            sys->target_pressure,
            sys->valve.opening * 100.0,
            sys->inlet_flow,
            sys->total_outflow,
            active_channel_name(sys->active_channel),
            ok_failed_name(sys->channel_a.failed),
            ok_failed_name(sys->channel_b.failed),
            sys->bus.sensor1_voltage,
            sys->bus.sensor2_voltage,
            leak_name(sys->leak_flow),
            engine_name(sys->engine_mode),
            sys->output.status_word_dw,
            sys->output.bnr_cabin_pressure,
            sys->output.bcd_cabin_pressure,
            sys->output.latched_fault_dw);
}

/* =============================================================================
 * Команды пульта. Каждая выставляет соответствующее поле в Input_t — реальная
 * обработка происходит в sard_apply_input (sard_cu.c).
 * ============================================================================= */

static void cmd_set_target_pressure(System *sys)
{
    char line[80];
    double pressure;

    printf("Enter target pressure, Pa: ");
    if (!read_line(line, (int)sizeof(line))) { printf("Error: input closed.\n"); return; }
    if (sscanf(line, "%lf", &pressure) != 1) { printf("Error: invalid value.\n"); return; }

    if (pressure < TARGET_PRESSURE_MIN_PA) {
        printf("Error: too low (min %.0f Pa).\n", TARGET_PRESSURE_MIN_PA); return;
    }
    if (pressure > TARGET_PRESSURE_MAX_PA) {
        printf("Error: too high (max %.0f Pa).\n", TARGET_PRESSURE_MAX_PA); return;
    }

    sys->input.panel_target_pressure = pressure;
    printf("Target pressure command sent to CU: %.0f Pa\n", pressure);
}

static void cmd_change_engine_mode(System *sys)
{
    char line[80];
    int mode;

    printf("Engine modes:\n0 - OFF\n1 - TAKEOFF\n2 - FLIGHT\n");
    printf("Select engine mode: ");
    if (!read_line(line, (int)sizeof(line))) { printf("Error: input closed.\n"); return; }
    if (sscanf(line, "%d", &mode) != 1 || mode < 0 || mode > 2) {
        printf("Error: invalid mode.\n"); return;
    }

    sys->input.panel_engine_request = mode;
    sys->input.engine_mode = (EngineMode)mode;
    printf("Engine mode command sent (0=OFF, 1=TAKEOFF, 2=FLIGHT): %d\n", mode);
}

static void cmd_set_leak(System *sys)
{
    char line[80];
    int mode;

    printf("Cabin leak:\n0 - none\n1 - small (0.10 kg/s)\n2 - large (0.40 kg/s)\n");
    printf("Select leak mode: ");
    if (!read_line(line, (int)sizeof(line))) { printf("Error: input closed.\n"); return; }
    if (sscanf(line, "%d", &mode) != 1 || mode < 0 || mode > 2) {
        printf("Error: invalid mode.\n"); return;
    }

    sys->input.panel_leak_mode = mode;
    printf("Leak command sent: %d\n", mode);
}

/* Привести букву к нижнему регистру (без локалей). */
static char normalize_command(char command)
{
    if (command >= 'A' && command <= 'Z') {
        return (char)(command - 'A' + 'a');
    }
    return command;
}

/* -----------------------------------------------------------------------------
 * Главный обработчик команд пульта. Возвращает 0 при команде 'q' (выход),
 * иначе 1 (продолжить симуляцию).
 * --------------------------------------------------------------------------- */
int sard_handle_command(System *sys)
{
    char line[80];
    char command;

    printf("\nPult [Enter - continue, p/e/a/b/s/d/v/l/r/q]: ");
    if (!read_line(line, (int)sizeof(line))) return 0;

    command = normalize_command(line[0]);

    /* Пустой ввод = "Enter" = продолжить. */
    if (command == '\n' || command == '\0') return 1;

    switch (command) {
    case 'p': cmd_set_target_pressure(sys); break;
    case 'e': cmd_change_engine_mode(sys); break;
    case 'a': sys->input.panel_fail_channel_a   = 1; printf("Pult: fail channel A request sent.\n"); break;
    case 'b': sys->input.panel_fail_channel_b   = 1; printf("Pult: fail channel B request sent.\n"); break;
    case 's': sys->input.panel_fail_sensor_1    = 1; printf("Pult: fail sensor 1 request sent.\n"); break;
    case 'd': sys->input.panel_fail_sensor_2    = 1; printf("Pult: fail sensor 2 request sent.\n"); break;
    case 'v': sys->input.panel_fail_valve_stuck = 1; printf("Pult: stuck valve request sent.\n"); break;
    case 'l': cmd_set_leak(sys); break;
    case 'r':
        /* Сигнал Reset на входе CU (требование п.3.8). */
        sys->input.panel_reset = 1;
        printf("Pult: Reset signal raised.\n");
        break;
    case 'q': return 0;
    default: printf("Unknown command.\n"); break;
    }

    return 1;
}

