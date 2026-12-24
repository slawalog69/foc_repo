/*Ниже — ядро FOC на C: преобразования Clarke/Park, PI-регуляторы 
токов Id/Iq и формирование PWM через SVPWM. Оно подходит как основа 
для TMS320F28062, но не является готовой прошивкой для конкретной платы:
 настройки ADC, ePWM, dead-time, защиты и датчика положения зависят от схемы.

Для FOC нужен угол ротора: от энкодера, резольвера или наблюдателя. 
Одних датчиков Холла обычно недостаточно для точного FOC на низких скоростях.*/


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

/*Пример структуры PWM ISR — функции hal_* здесь нужно реализовать под вашу плату и заголовки TI:*/

volatile FOCController g_foc;
volatile uint16_t g_trip_fault;


/* Синтаксис ISR зависит от компилятора и настроек проекта TI. */
__interrupt void pwm_control_isr(void)
{
    float ia, ib;

    hal_read_currents(&ia, &ib);

    g_foc.ia = ia;
    g_foc.ib = ib;
    g_foc.vbus = hal_read_dc_bus();
    g_foc.theta_e = hal_get_electrical_angle_rad();

    if (hal_fault_active() || g_trip_fault) {
        hal_force_pwm_off();
        pi_reset((PIController *)&g_foc.pi_d);
        pi_reset((PIController *)&g_foc.pi_q);
    } else {
        FOCOutput o = foc_step((FOCController *)&g_foc);

        if (o.valid) {
            hal_write_pwm(o.duty_a, o.duty_b, o.duty_c);
        } else {
            hal_force_pwm_off();
        }
    }

    /* Здесь также нужно подтвердить/сбросить флаг прерывания ePWM. */
}

/*Ниже пример для TMS320F28062: GPIO0–GPIO5 назначаются как ePWM1A/B, ePWM2A/B, ePWM3A/B. 
Модули формируют центрированную PWM с комплементарными выходами и dead-band.

Код рассчитан на заголовки TI DSP2806x_Device.h и DSP2806x_Examples.h. Предполагается, 
что системные тактовые частоты уже настроены, а SYSCLK_HZ задан верно.*/
#include "DSP2806x_Device.h"
#include "DSP2806x_Examples.h"
#include <stdint.h>

/*
 * Пример для SYSCLK = 90 MHz.
 * Замените на фактическую частоту после настройки PLL.
 */
#define SYSCLK_HZ       90000000UL
#define PWM_FREQ_HZ       20000UL

/*
 * Dead-band в тактах TBCLK.
 * При делителях TBCLK = 1 и SYSCLK = 90 MHz:
 * 90 тиков = 1 мкс.
 * Значение нужно подобрать под силовой каскад и драйвер.
 */
#define DEAD_BAND_TICKS       90U

/*
 * Инициализация одного ePWM.
 * master = 1 для ePWM1, который задаёт синхронизацию;
 * master = 0 для ePWM2/3.
 */
#define CONFIG_EPWM(P, MASTER)                                      \
    do {                                                            \
        (P).TBCTL.bit.CTRMODE   = TB_COUNT_UPDOWN;                   \
        (P).TBCTL.bit.PHSEN     = TB_DISABLE;                        \
        (P).TBCTL.bit.HSPCLKDIV = TB_DIV1;                           \
        (P).TBCTL.bit.CLKDIV    = TB_DIV1;                           \
        (P).TBCTL.bit.PRDLD     = TB_SHADOW;                         \
        (P).TBCTR               = 0U;                               \
        (P).TBPRD               = (uint16_t)tbprd;                   \
                                                                    \
        if (MASTER)                                                  \
            (P).TBCTL.bit.SYNCOSEL = TB_CTR_ZERO;                    \
        else                                                        \
            (P).TBCTL.bit.SYNCOSEL = TB_SYNC_DISABLE;                \
                                                                    \
        /* CMPA загружается в shadow-регистр на нулевом счётчике. */ \
        (P).CMPCTL.bit.SHDWAMODE = CC_SHADOW;                        \
        (P).CMPCTL.bit.LOADAMODE = CC_CTR_ZERO;                      \
        (P).CMPA.half.CMPA       = (uint16_t)(tbprd / 2U);            \
                                                                    \
        /* ePWMxA: переключение на совпадениях вверх/вниз. */        \
        (P).AQCTLA.bit.CAU = AQ_CLEAR;                               \
        (P).AQCTLA.bit.CAD = AQ_SET;                                 \
                                                                    \
        /* ePWMxB формируется dead-band-блоком как комплементарный. */\
        (P).DBCTL.bit.IN_MODE  = DBA_ALL;                            \
        (P).DBCTL.bit.OUT_MODE = DB_FULL_ENABLE;                     \
        (P).DBCTL.bit.POLSEL   = DB_ACTV_HIC;                        \
        (P).DBRED.bit.DBRED    = DEAD_BAND_TICKS;                    \
        (P).DBFED.bit.DBFED    = DEAD_BAND_TICKS;                    \
                                                                    \
        /* Счётчики останавливаются при отладочной паузе CPU. */      \
        (P).TBCTL.bit.FREE_SOFT = 2;                                 \
    } while (0)


void InitEPwmGPIOAndModules(void)
{
    uint32_t tbprd;

    /*
     * При up-down счёте период PWM равен:
     * T_pwm = 2 * TBPRD / TBCLK.
     *
     * Здесь делители TBCLK установлены в 1.
     */
    if (PWM_FREQ_HZ == 0UL)
        return;

    tbprd = SYSCLK_HZ / (2UL * PWM_FREQ_HZ);

    if ((tbprd == 0UL) || (tbprd > 65535UL))
        return;

    /*
     * Сначала останавливаем TBCLK и включаем тактирование ePWM.
     * Изменение системных регистров — под EALLOW.
     */
    EALLOW;

    SysCtrlRegs.PCLKCR0.bit.TBCLKSYNC = 0;

    SysCtrlRegs.PCLKCR1.bit.EPWM1ENCLK = 1;
    SysCtrlRegs.PCLKCR1.bit.EPWM2ENCLK = 1;
    SysCtrlRegs.PCLKCR1.bit.EPWM3ENCLK = 1;

    /*
     * До переключения на периферийную функцию задаём GPIO0–5
     * низкий уровень. Это не заменяет аппаратное отключение драйвера.
     */
    GpioCtrlRegs.GPAPUD.bit.GPIO0 = 1;   // отключить внутреннюю подтяжку
    GpioCtrlRegs.GPAPUD.bit.GPIO1 = 1;
    GpioCtrlRegs.GPAPUD.bit.GPIO2 = 1;
    GpioCtrlRegs.GPAPUD.bit.GPIO3 = 1;
    GpioCtrlRegs.GPAPUD.bit.GPIO4 = 1;
    GpioCtrlRegs.GPAPUD.bit.GPIO5 = 1;

    GpioCtrlRegs.GPADIR.bit.GPIO0 = 1;
    GpioCtrlRegs.GPADIR.bit.GPIO1 = 1;
    GpioCtrlRegs.GPADIR.bit.GPIO2 = 1;
    GpioCtrlRegs.GPADIR.bit.GPIO3 = 1;
    GpioCtrlRegs.GPADIR.bit.GPIO4 = 1;
    GpioCtrlRegs.GPADIR.bit.GPIO5 = 1;

    GpioDataRegs.GPACLEAR.all = 0x003FU;  // очистить GPIO0–GPIO5

    /*
     * Мультиплексирование:
     * GPIO0 = EPWM1A, GPIO1 = EPWM1B
     * GPIO2 = EPWM2A, GPIO3 = EPWM2B
     * GPIO4 = EPWM3A, GPIO5 = EPWM3B
     */
    GpioCtrlRegs.GPAMUX1.bit.GPIO0 = 1;
    GpioCtrlRegs.GPAMUX1.bit.GPIO1 = 1;
    GpioCtrlRegs.GPAMUX1.bit.GPIO2 = 1;
    GpioCtrlRegs.GPAMUX1.bit.GPIO3 = 1;
    GpioCtrlRegs.GPAMUX1.bit.GPIO4 = 1;
    GpioCtrlRegs.GPAMUX1.bit.GPIO5 = 1;

    EDIS;

    /*
     * Все три ePWM работают с одинаковыми периодом и фазой.
     * ePWM1 — master; ePWM2/3 запускаются одновременно при
     * повторном включении TBCLKSYNC.
     */
    CONFIG_EPWM(EPwm1Regs, 1);
    CONFIG_EPWM(EPwm2Regs, 0);
    CONFIG_EPWM(EPwm3Regs, 0);

    EALLOW;
    SysCtrlRegs.PCLKCR0.bit.TBCLKSYNC = 1;
    EDIS;
}

/*
При SYSCLK_HZ = 90 МГц и PWM_FREQ_HZ = 20 кГц расчёт даёт TBPRD = 2250.
DEAD_BAND_TICKS задаётся в тактах TBCLK. При TBCLK 90 МГц один тик — примерно 11,1 нс;
 подбирать dead-time нужно по требованиям драйвера и силовых ключей.
Функция запускает PWM сразу после включения TBCLKSYNC. На время инициализации держите 
вход Enable драйвера затворов выключенным. Нужны также внешние подтяжки, обеспечивающие 
безопасное состояние входов драйвера при сбросе процессора.
Для обновления скважности записывайте новое значение в EPwm1Regs.CMPA.half.CMPA, 
EPwm2Regs.CMPA.half.CMPA, EPwm3Regs.CMPA.half.CMPA. Для FOC желательно обновлять 
все три значения синхронно и предусмотреть аппаратный Trip-Zone для аварийного отключения.
В некоторых версиях заголовков TI имена констант или полей могут немного отличаться; 
сверяйте их с DSP2806x_EPwm.h из используемого C2000Ware/ControlSUITE.
*/

//=============================

/*ePWM1A/B, ePWM2A/B, ePWM3A/B задают три полумоста. Входы duty_a/b/c — скважности 
верхних выходов A; нижние выходы B формируются dead-band-блоком как комплементарные.*/

#include "DSP2806x_Device.h"

#define PWM_MIN_CMP_TICKS   2U   // не допускать CMPA=0
#define PWM_MAX_CMP_TICKS   2U   // запас до TBPRD

static float clamp_duty(float duty)
{
    // Условие также заменяет NaN на безопасное значение.
    if (!(duty >= 0.0f))
        return 0.0f;

    if (duty > 1.0f)
        return 1.0f;

    return duty;
}

static Uint16 duty_to_cmp(float duty, Uint16 tbprd)
{
    Uint32 cmp;

    duty = clamp_duty(duty);

    // При AQ-настройке CAU=CLEAR, CAD=SET
    // доля высокого уровня ePWMxA приблизительно равна CMPA/TBPRD.
    cmp = (Uint32)(duty * (float)tbprd + 0.5f);

    if (cmp < PWM_MIN_CMP_TICKS)
        cmp = PWM_MIN_CMP_TICKS;

    if (cmp > ((Uint32)tbprd - PWM_MAX_CMP_TICKS))
        cmp = (Uint32)tbprd - PWM_MAX_CMP_TICKS;

    return (Uint16)cmp;
}

void hal_write_pwm(float duty_a, float duty_b, float duty_c)
{
    Uint16 tbprd;
    Uint16 cmp_a;
    Uint16 cmp_b;
    Uint16 cmp_c;

    tbprd = EPwm1Regs.TBPRD;

    // Защита от некорректной конфигурации.
    if (tbprd <= (PWM_MIN_CMP_TICKS + PWM_MAX_CMP_TICKS))
        return;

    cmp_a = duty_to_cmp(duty_a, tbprd);
    cmp_b = duty_to_cmp(duty_b, tbprd);
    cmp_c = duty_to_cmp(duty_c, tbprd);

    /*
     * CMPA настроен на shadow-загрузку при CTR=ZERO.
     * Значения вступят в действие на ближайшем событии загрузки.
     */
    EPwm1Regs.CMPA.half.CMPA = cmp_a;
    EPwm2Regs.CMPA.half.CMPA = cmp_b;
    EPwm3Regs.CMPA.half.CMPA = cmp_c;
}

//=========================
/*Для F28062 лучше использовать software one-shot trip (OST) через Trip-Zone. 
Сначала настройте действие для выходов ePWM: при trip оба выхода каждой пары 
принудительно переходят в низкий уровень.*/

/* Вызвать один раз при инициализации ePWM. */
void hal_configure_pwm_trip(void)
{
    EALLOW;

    EPwm1Regs.TZCTL.bit.TZA = TZ_FORCE_LO;
    EPwm1Regs.TZCTL.bit.TZB = TZ_FORCE_LO;

    EPwm2Regs.TZCTL.bit.TZA = TZ_FORCE_LO;
    EPwm2Regs.TZCTL.bit.TZB = TZ_FORCE_LO;

    EPwm3Regs.TZCTL.bit.TZA = TZ_FORCE_LO;
    EPwm3Regs.TZCTL.bit.TZB = TZ_FORCE_LO;

    EDIS;
}

/* Отключить PWM и оставить trip защёлкнутым. */
void hal_force_pwm_off(void)
{
    EALLOW;

    EPwm1Regs.TZFRC.bit.OST = 1;
    EPwm2Regs.TZFRC.bit.OST = 1;
    EPwm3Regs.TZFRC.bit.OST = 1;

    EDIS;
}
/*hal_force_pwm_off() не сбрасывает trip: новые значения CMPA 
не включат выходы, пока защёлка OST установлена. Это полезно 
при аварии — PWM не включится сам после следующего периода.

Сбрасывать OST следует отдельной процедурой только после 
устранения причины аварии и проверки безопасного состояния драйвера:*/
void hal_clear_pwm_trip(void)
{
    EALLOW;

    EPwm1Regs.TZCLR.bit.OST = 1;
    EPwm2Regs.TZCLR.bit.OST = 1;
    EPwm3Regs.TZCLR.bit.OST = 1;

    EDIS;
}

/*Низкий уровень на выводах процессора не обязательно означает 
выключенное состояние для любого драйвера. Для реальной силовой 
платы предусмотрите отдельный сигнал ENABLE драйвера с безопасным 
состоянием при сбросе, а аппаратные аварии подключайте к Trip-Zone 
или входу отключения драйвера.*/





