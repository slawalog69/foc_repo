/*Ниже — ядро FOC на C: преобразования Clarke/Park, PI-регуляторы 
токов Id/Iq и формирование PWM через SVPWM. Оно подходит как основа 
для TMS320F28062, но не является готовой прошивкой для конкретной платы:
 настройки ADC, ePWM, dead-time, защиты и датчика положения зависят от схемы.

Для FOC нужен угол ротора: от энкодера, резольвера или наблюдателя. 
Одних датчиков Холла обычно недостаточно для точного FOC на низких скоростях.*/



#include "main.h"
 
volatile FOCController g_foc;
volatile uint16_t g_trip_fault;


/*Ниже пример для TMS320F28062: GPIO0–GPIO5 назначаются как ePWM1A/B, ePWM2A/B, ePWM3A/B. 
Модули формируют центрированную PWM с комплементарными выходами и dead-band.

Код рассчитан на заголовки TI DSP2806x_Device.h и DSP2806x_Examples.h. Предполагается, 
что системные тактовые частоты уже настроены, а SYSCLK_HZ задан верно.*/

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


