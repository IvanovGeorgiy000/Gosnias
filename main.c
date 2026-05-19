/* =============================================================================
 * main.c — точка входа в программу САРД.
 * ============================================================================= */

#include <stdio.h>

#include "sard_defs.h"

int main(void)
{
    System sys;
    int running;

    /* Отключить буферизацию stdout, чтобы телеметрия выводилась построчно. */
    setvbuf(stdout, NULL, _IONBF, 0);

    /* Подготовка модели и лога. */
    sard_init_system(&sys);
    sard_open_log("sard_log.csv");
    sard_print_header();

    /* Главный цикл: симулируем 2с -> ждём команду пульта -> повторяем. */
    running = 1;
    while (running) {
        sard_run_telemetry_block(&sys);
        running = sard_handle_command(&sys);
    }

    sard_close_log();
    printf("Simulation stopped. Log written to sard_log.csv\n");
    return 0;
}
