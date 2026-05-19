/* =============================================================================
 * sard_lib.c — собственная библиотека математических и сигнальных функций.
 *
 * Реализованы вручную, без подключения math.h (требование задания).
 * Включает все обязательные функции из п.2 задания:
 *   - sard_integral     (интеграл с насыщением);
 *   - sard_delay_signal (сигнальная задержка);
 *   - sard_latch        (защёлка);
 *   - sard_abs          (модуль);
 *   - sard_interpolate  (табличная линейная интерполяция);
 *   - sard_clamp        (ограничитель).
 *
 * А также вспомогательные:
 *   - sard_sqrt_newton  (квадратный корень методом Ньютона — для расчёта
 *                        расхода через клапан по корню перепада давлений);
 *   - sard_rate_limit   (ограничитель скорости — для физики клапана);
 *   - sard_lerp         (линейная интерполяция между двумя точками);
 *   - sard_delay_ms     (задержка реального времени — для удобства вывода);
 *   - sard_encode_bnr / sard_decode_bnr (ARINC-429 BNR);
 *   - sard_encode_bcd / sard_decode_bcd (ARINC-429 BCD).
 * ============================================================================= */

#include "sard_defs.h"

#include <time.h>

/* Ограничитель: обрезает значение по нижней и верхней границе. */
double sard_clamp(double value, double min_value, double max_value)
{
    if (value < min_value) {
        return min_value;
    }
    if (value > max_value) {
        return max_value;
    }
    return value;
}

/* Модуль числа |x|. */
double sard_abs(double value)
{
    if (value < 0.0) {
        return -value;
    }
    return value;
}

/* Ограничитель скорости изменения.
 * Двигает current к target не быстрее, чем на max_delta за один вызов.
 * Используется в модели клапана для имитации конечной скорости актуатора. */
double sard_rate_limit(double current, double target, double max_delta)
{
    double delta;

    if (max_delta < 0.0) {
        max_delta = -max_delta;
    }

    delta = target - current;

    if (delta > max_delta) {
        return current + max_delta;
    }
    if (delta < -max_delta) {
        return current - max_delta;
    }

    return target;
}

/* Линейная интерполяция между двумя точками: lerp(a, b, 0) = a, lerp(a, b, 1) = b. */
double sard_lerp(double start, double end, double t)
{
    t = sard_clamp(t, 0.0, 1.0);
    return start + (end - start) * t;
}

/* Квадратный корень методом Ньютона (без math.h).
 * Итерация: x_{n+1} = (x_n + value/x_n) / 2. Сходится квадратично,
 * 20 итераций с запасом достаточно для double. */
double sard_sqrt_newton(double value)
{
    double guess;
    int i;

    if (value <= 0.0) {
        return 0.0;
    }

    if (value < 1.0) {
        guess = 1.0;
    } else {
        guess = value;
    }

    for (i = 0; i < 20; i++) {
        guess = 0.5 * (guess + value / guess);
    }

    return guess;
}

/* Задержка реального времени busy-wait по clock().
 * Используется только для удобства восприятия телеметрии в терминале. */
void sard_delay_ms(unsigned int ms)
{
    clock_t start;
    double ticks_to_wait;

    if (ms == 0u) {
        return;
    }

    start = clock();
    ticks_to_wait = ((double)ms * (double)CLOCKS_PER_SEC) / 1000.0;

    while ((double)(clock() - start) < ticks_to_wait) {
    }
}

/* Интеграл с насыщением (anti-windup).
 * accumulator += value · dt, затем обрезается по [min_val, max_val].
 * Применяется в ПИ-регуляторе и в любых местах накопления ошибки. */
double sard_integral(double accumulator, double value, double dt,
                     double min_val, double max_val)
{
    accumulator += value * dt;
    return sard_clamp(accumulator, min_val, max_val);
}

/* Сигнальная задержка по буферу FIFO.
 * Буфер хранит историю: buffer[0] — самое старое, buffer[length-1] — самое новое.
 * Возвращает значение, отстающее от текущего на delay_steps тактов.
 * Используется в модели датчика для имитации транспортного запаздывания. */
double sard_delay_signal(const double *buffer, int length, int delay_steps)
{
    int index;

    if (buffer == 0 || length <= 0) {
        return 0.0;
    }

    index = length - 1 - delay_steps;
    if (index < 0) {
        index = 0;
    }

    return buffer[index];
}

/* Защёлка (триггер): при condition==1 — защёлкнуть новое значение,
 * иначе — сохранить старое. Применяется для фиксации первого отказа в DW. */
double sard_latch(double current, double new_value, int condition)
{
    if (condition) {
        return new_value;
    }
    return current;
}

/* Линейная интерполяция по таблице узлов.
 * x_table должен быть монотонно возрастающим.
 * За границами возвращаются крайние значения y (без экстраполяции).
 * Используется для характеристики выпускного клапана. */
double sard_interpolate(const double *x_table, const double *y_table,
                        int table_size, double x)
{
    int i;
    double t;

    if (table_size <= 0 || x_table == 0 || y_table == 0) {
        return 0.0;
    }
    if (table_size == 1) {
        return y_table[0];
    }
    if (x <= x_table[0]) {
        return y_table[0];
    }
    if (x >= x_table[table_size - 1]) {
        return y_table[table_size - 1];
    }

    for (i = 0; i < table_size - 1; i++) {
        if (x >= x_table[i] && x <= x_table[i + 1]) {
            t = (x - x_table[i]) / (x_table[i + 1] - x_table[i]);
            return y_table[i] + t * (y_table[i + 1] - y_table[i]);
        }
    }

    return y_table[table_size - 1];
}

/* =============================================================================
 * ARINC-429 кодирование/декодирование.
 *
 * BNR (Binary Numerical Representation):
 *   - старший бит = знак (1 = отрицательное число);
 *   - остальные bits бит = магнитуда (без знака);
 *   - вес LSB = scale / (2^bits − 1) — фактически линейная шкала.
 *
 * BCD (Binary-Coded Decimal):
 *   - значение записано по 4 бита на десятичную цифру;
 *   - удобно для индикации на табло без преобразований.
 * ============================================================================= */
unsigned int sard_encode_bnr(double value, double scale, int bits)
{
    int negative;
    unsigned int max_val;
    unsigned int encoded;

    negative = 0;
    if (value < 0.0) {
        negative = 1;
        value = -value;
    }

    if (value > scale) {
        value = scale;
    }

    max_val = (1u << bits) - 1u;
    encoded = (unsigned int)(value / scale * (double)max_val);

    if (encoded > max_val) {
        encoded = max_val;
    }
    if (negative) {
        encoded |= (1u << bits);
    }

    return encoded;
}

double sard_decode_bnr(unsigned int word, double scale, int bits)
{
    unsigned int max_val;
    unsigned int magnitude;
    double value;
    int negative;

    max_val = (1u << bits) - 1u;
    negative = (word >> bits) & 1u;
    magnitude = word & max_val;

    value = (double)magnitude / (double)max_val * scale;

    if (negative) {
        value = -value;
    }

    return value;
}

unsigned int sard_encode_bcd(int value, int digits)
{
    unsigned int result;
    int i;
    int digit;

    result = 0u;

    if (value < 0) {
        value = -value;
    }

    for (i = 0; i < digits; i++) {
        digit = value % 10;
        result |= ((unsigned int)digit << (i * 4));
        value /= 10;
    }

    return result;
}

int sard_decode_bcd(unsigned int word, int digits)
{
    int result;
    int i;
    int digit;
    int multiplier;

    result = 0;
    multiplier = 1;

    for (i = 0; i < digits; i++) {
        digit = (int)((word >> (i * 4)) & 0x0Fu);
        if (digit > 9) {
            digit = 9;
        }
        result += digit * multiplier;
        multiplier *= 10;
    }

    return result;
}
