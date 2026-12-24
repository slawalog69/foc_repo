/*
ядро FOC на C: преобразования Clarke/Park, PI-регуляторы токов Id/Iq и 
формирование PWM через SVPWM. Оно подходит как основа для TMS320F28062, 
но не является готовой прошивкой для конкретной платы: настройки ADC, 
ePWM, dead-time, защиты и датчика положения зависят от схемы.

Для FOC нужен угол ротора: от энкодера, резольвера или наблюдателя. 
Одних датчиков Холла обычно недостаточно для точного FOC на низких скоростях.


*/


#include <math.h>
#include <stdint.h>

#include "main.h"


static float clampf_local(float x, float lo, float hi)
{
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

static float wrap_angle(float a)
{
    while (a >= FOC_TWO_PI) a -= FOC_TWO_PI;
    while (a < 0.0f)        a += FOC_TWO_PI;
    return a;
}

static void pi_reset(PIController *pi)
{
    pi->integral = 0.0f;
}

/*
 * PI с простым conditional integration:
 * интегратор не накапливается, если выход насыщен и ошибка
 * продолжает уводить его в насыщение.
 */
static float pi_run(PIController *pi, float error, float dt)
{
    float proposed_integral = pi->integral + pi->ki * error * dt;
    float unsaturated = pi->kp * error + proposed_integral;
    float saturated = clampf_local(unsaturated, pi->out_min, pi->out_max);

    if ((unsaturated == saturated) ||
        ((unsaturated > pi->out_max) && (error < 0.0f)) ||
        ((unsaturated < pi->out_min) && (error > 0.0f))) {
        pi->integral = proposed_integral;
    }

    return saturated;
}

void foc_init(FOCController *foc, float pwm_period_s)
{
    foc->ia = 0.0f;
    foc->ib = 0.0f;
    foc->vbus = 0.0f;
    foc->theta_e = 0.0f;
    foc->id_ref = 0.0f;
    foc->iq_ref = 0.0f;
    foc->dt = pwm_period_s;

    // Это только стартовые заглушки, а не готовые коэффициенты.
    // Настраиваются под двигатель, датчики тока и частоту PWM.
    foc->pi_d.kp = 0.0f;
    foc->pi_d.ki = 0.0f;
    foc->pi_d.out_min = 0.0f;
    foc->pi_d.out_max = 0.0f;
    pi_reset(&foc->pi_d);

    foc->pi_q.kp = 0.0f;
    foc->pi_q.ki = 0.0f;
    foc->pi_q.out_min = 0.0f;
    foc->pi_q.out_max = 0.0f;
    pi_reset(&foc->pi_q);
}

/*
 * Выполняется каждый PWM-период после получения измерений ADC
 * и актуального электрического угла.
 */
FOCOutput foc_step(FOCController *foc)
{
    FOCOutput out = {0.5f, 0.5f, 0.5f, 0.0f, 0.0f, 0u};

    if ((foc->dt <= 0.0f) || (foc->vbus <= 1.0f)) {
        return out;
    }

    const float theta = wrap_angle(foc->theta_e);
    const float c = cosf(theta);
    const float s = sinf(theta);

    // Clarke для трёхпроводного двигателя: ic = -ia - ib.
    const float i_alpha = foc->ia;
    const float i_beta  = (foc->ia + 2.0f * foc->ib) * FOC_INV_SQRT3;

    // Park
    const float id =  i_alpha * c + i_beta * s;
    const float iq = -i_alpha * s + i_beta * c;

    out.id = id;
    out.iq = iq;

    // Линейный предел напряжения для SVPWM.
    const float v_limit = foc->vbus * FOC_INV_SQRT3;

    foc->pi_d.out_min = -v_limit;
    foc->pi_d.out_max =  v_limit;
    foc->pi_q.out_min = -v_limit;
    foc->pi_q.out_max =  v_limit;

    float vd = pi_run(&foc->pi_d, foc->id_ref - id, foc->dt);
    float vq = pi_run(&foc->pi_q, foc->iq_ref - iq, foc->dt);

    // Ограничение суммарного вектора напряжения.
    const float vmag = sqrtf(vd * vd + vq * vq);
    if (vmag > v_limit && vmag > 0.0f) {
        const float scale = v_limit / vmag;
        vd *= scale;
        vq *= scale;
    }

    // Inverse Park
    const float v_alpha = vd * c - vq * s;
    const float v_beta  = vd * s + vq * c;

    // Обратное Clarke: фазные опорные напряжения.
    const float va = v_alpha;
    const float vb = -0.5f * v_alpha + 0.5f * FOC_SQRT3 * v_beta;
    const float vc = -0.5f * v_alpha - 0.5f * FOC_SQRT3 * v_beta;

    // SVPWM через добавление common-mode составляющей.
    float vmax = va;
    if (vb > vmax) vmax = vb;
    if (vc > vmax) vmax = vc;

    float vmin = va;
    if (vb < vmin) vmin = vb;
    if (vc < vmin) vmin = vc;

    const float v_offset = -0.5f * (vmax + vmin);

    out.duty_a = clampf_local(0.5f + (va + v_offset) / foc->vbus,
                              0.0f, 1.0f);
    out.duty_b = clampf_local(0.5f + (vb + v_offset) / foc->vbus,
                              0.0f, 1.0f);
    out.duty_c = clampf_local(0.5f + (vc + v_offset) / foc->vbus,
                              0.0f, 1.0f);

    out.valid = 1u;
    return out;
}

volatile FOCController g_foc;
volatile uint16_t g_trip_fault;
  

/*Что нужно настроить для реального F28062
ADC: запускать измерение токов синхронно с ePWM, желательно в подходящей точке периода; 
учесть смещение датчиков тока.
ePWM: центрированная PWM, комплементарные выходы, dead-time и аппаратный Trip-Zone. 
При аварии PWM должен отключаться аппаратно, а не только кодом ISR.
Угол ротора: theta_e — именно электрический угол с учётом числа пар полюсов и 
калиброванного смещения: theta_e = pole_pairs * theta_mech + offset.
Настройка PI: коэффициенты зависят от двигателя, индуктивности/сопротивления обмоток,
 масштаба датчиков, частоты PWM и периода регулятора. Нулевые значения в foc_init() оставлены намеренно.
Запуск: сначала проверить полярность измерений, угол, порядок фаз и отключение 
по аварии при ограниченном токе. Не включать силовую часть, пока это не проверено.
На C28x вызовы sinf, cosf и sqrtf в ISR могут быть дорогими. В рабочей версии 
обычно применяют таблицу sin/cos или библиотеку TI IQmath, а также проверяют время 
выполнения ISR. Для конкретного проекта понадобятся модель F28062/компилятор TI, 
схема силовой части, датчик положения и параметры двигателя.
*/

