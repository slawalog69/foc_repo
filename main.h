

#include <math.h>
#include <stdint.h>
#include "F2806x_Device.h" 
#include "F2806x_Examples.h"  

#ifndef _PWM_H_
#define _PWM_H_


#define FOC_PI             3.14159265358979323846f
#define FOC_TWO_PI         6.28318530717958647692f
#define FOC_SQRT3          1.73205080756887729353f
#define FOC_INV_SQRT3      0.57735026918962576451f

/*
 * Пример для SYSCLK = 90 MHz.
 * Замените на фактическую частоту после настройки PLL.
 */
#define SYSCLK_HZ       90000000UL
#define PWM_FREQ_HZ       10000UL

 

#define PWM_MIN_CMP_TICKS   2U   // не допускать CMPA=0
#define PWM_MAX_CMP_TICKS   2U   // запас до TBPRD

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
 * master = 0 для ePWM2/3. TB_COUNT_UP
 */
#define CONFIG_EPWM(P, MASTER, tbPRD)                                      \
    do {                                                            \
        (P).TBCTL.bit.CTRMODE   = TB_COUNT_UPDOWN;                   \
        (P).TBCTL.bit.PHSEN     = TB_DISABLE;                        \
        (P).TBCTL.bit.HSPCLKDIV = TB_DIV1;                           \
        (P).TBCTL.bit.CLKDIV    = TB_DIV1;                           \
        (P).TBCTL.bit.PRDLD     = TB_SHADOW;                         \
        (P).TBCTR               = 0U;                               \
        (P).TBPRD               = (uint16_t)tbPRD;                   \
                                                                    \
        if (MASTER)                                                  \
            (P).TBCTL.bit.SYNCOSEL = TB_CTR_ZERO;                    \
        else                                                        \
            (P).TBCTL.bit.SYNCOSEL = TB_SYNC_DISABLE;                \
                                                                    \
        /* CMPA загружается в shadow-регистр на нулевом счётчике. */ \
        (P).CMPCTL.bit.SHDWAMODE = CC_SHADOW;                        \
        (P).CMPCTL.bit.LOADAMODE = CC_CTR_ZERO;                      \
        (P).CMPA.half.CMPA       = (uint16_t)(tbPRD / 2U);            \
                                                                    \
        /* ePWMxA: переключение на совпадениях вверх/вниз. */        \
        (P).AQCTLA.bit.CAU = AQ_CLEAR;                               \
        (P).AQCTLA.bit.CAD = AQ_SET;                                 \
                                                                    \
        /* ePWMxB формируется dead-band-блоком как комплементарный. */\
        (P).DBCTL.bit.IN_MODE  = DBA_ALL;                            \
        (P).DBCTL.bit.OUT_MODE = DB_FULL_ENABLE;                     \
        (P).DBCTL.bit.POLSEL   = DB_ACTV_HIC;                        \
        (P).DBRED   = DEAD_BAND_TICKS;                    \
        (P).DBFED   = DEAD_BAND_TICKS;                    \
                                                                    \
        /* Счётчики останавливаются при отладочной паузе CPU. */      \
        (P).TBCTL.bit.FREE_SOFT = 2;                                 \
    } while (0)



typedef struct {
    float kp;
    float ki;       // Ki в единицах "выход / (ошибка * секунда)"
    float integral;
    float out_min;
    float out_max;
} PIController;

typedef struct {
    // Входы одного цикла управления
    float ia;               // ток фазы A, амперы
    float ib;               // ток фазы B, амперы
    float vbus;             // напряжение DC-шины, вольты
    float theta_e;          // электрический угол ротора, радианы

    // Задания
    float id_ref;           // обычно 0 для поверхностного PMSM/BLDC
    float iq_ref;           // задаёт момент; знак задаёт направление

    // Период вызова регулятора
    float dt;

    PIController pi_d;
    PIController pi_q;
} FOCController;

typedef struct {
    float duty_a;           // 0.0 ... 1.0
    float duty_b;
    float duty_c;
    float id;
    float iq;
    uint16_t valid;
} FOCOutput;
void hal_write_pwm(float duty_a, float duty_b, float duty_c);
// extern void hal_write_pwm(float duty_a, float duty_b, float duty_c);
void hal_force_pwm_off(void);

/* Адаптеры аппаратного уровня — реализуются для конкретной платы. */
extern void hal_read_currents(float *ia, float *ib);
extern float hal_read_dc_bus(void);
extern float hal_get_electrical_angle_rad(void); 
extern Bool hal_fault_active(void); 

extern FOCOutput foc_step(FOCController *foc);
extern  void pi_reset(PIController *pi);
__interrupt void pwm_control_isr(void);

void InitEPwmGPIOAndModules(void);


//==================
extern  void ini_ResolverSimulanor();
extern float get_Angle_RAD();
__interrupt void cpu_timer2_isr(void) ;
#endif
