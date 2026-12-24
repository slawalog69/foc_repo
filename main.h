#ifndef _PWM_H_
#define _PWM_H_


#include "F2806x_Device.h"


#define FOC_PI             3.14159265358979323846f
#define FOC_TWO_PI         6.28318530717958647692f
#define FOC_SQRT3          1.73205080756887729353f
#define FOC_INV_SQRT3      0.57735026918962576451f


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
extern uint16_t hal_fault_active(void); 

#endif
