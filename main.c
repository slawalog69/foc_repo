

#include "main.h"
/**
 * main.c
 */
void std_drv_ini();
int main(void)
{
	std_drv_ini();
    EALLOW;
    PieVectTable.EPWM1_INT = &pwm_control_isr;
    EDIS;    // This is needed to disable write to EALLOW protected registers
    // ini_ResolverSimulanor();
	InitEPwmGPIOAndModules( );
    
    EALLOW;
    GpioCtrlRegs.GPBMUX1.bit.GPIO42 = 0;  // 0=GPIO
    GpioCtrlRegs.GPBDIR.bit.GPIO42 = 1;	  // 1=OUTput,  0=INput 
    GpioDataRegs.GPBCLEAR.bit.GPIO42 = 1; // uncomment if --> Set Low initially 
    EDIS;    // This is needed to disable write to EALLOW protected registers
       
    // Interrupts that are used in this example are re-mapped to
    // ISR functions found within this file.
ini_ResolverSimulanor();

    EPwm1Regs.ETSEL.bit.INTSEL = ET_CTR_ZERO; // ET_CTR_PRDZERO;     // Select INT on Zero event
    EPwm1Regs.ETSEL.bit.INTEN = 1;  // Enable INT
    EPwm1Regs.ETPS.bit.INTPRD =  ET_1ST;  //   ET_3RD;   //  // Generate INT on 1st event
//Разрешить CPU-линию INT14 (PIE для TINT2 не нужен!)
  IER |= M_INT14;
  IER |= M_INT3;
  
    PieCtrlRegs.PIEIER3.bit.INTx1 = 1;

    EINT;   // Enable Global interrupt INTM
    ERTM;   // Enable Global realtime interrupt DBGM
// Globals
    while(1){
        
    }
	return 0;
}

//=========================
void std_drv_ini(){
 //
    // Step 1. Initialize System Control:
    // PLL, WatchDog, enable Peripheral Clocks
    // This example function is found in the F2806x_SysCtrl.c file.
    //
    InitSysCtrl(); 
    // Step 2. Initialize GPIO:
    // This example function is found in the F2806x_Gpio.c file and
    // illustrates how to set the GPIO to it's default state.
    //
    // InitGpio();  // Skipped for this example

    //
    // Step 3. Clear all interrupts and initialize PIE vector table:
    // Disable CPU interrupts
    //
    DINT; 
    // Initialize the PIE control registers to their default state.
    // The default state is all PIE interrupts disabled and flags
    // are cleared.
    // This function is found in the F2806x_PieCtrl.c file.
    //
    InitPieCtrl();
 
    // Disable CPU interrupts and clear all CPU interrupt flags:
    //
    IER = 0x0000;
    IFR = 0x0000;
 
    // Initialize the PIE vector table with pointers to the shell Interrupt
    // Service Routines (ISR).
    // This will populate the entire table, even if the interrupt
    // is not used in this example.  This is useful for debug purposes.
    // The shell ISR routines are found in F2806x_DefaultIsr.c.
    // This function is found in F2806x_PieVect.c.
    //
    InitPieVectTable();
 

 
    // Step 4. Initialize all the Device Peripherals:
    // This function is found in F2806x_InitPeripherals.c
    // InitPeripherals(); // Not required for this example
    //
    // InitAdc();  // For this example, init the ADC
    // AdcOffsetSelfCal();
 
    // return NO_ERR;
}

extern FOCController g_foc;
/* Синтаксис ISR зависит от компилятора и настроек проекта TI. */
__interrupt void pwm_control_isr(void)
{
    // float ia, ib;

    hal_read_currents( &g_foc.ia, &g_foc.ib); //  (&ia, &ib);

    // g_foc.ia = ia;
    // g_foc.ib = ib;
    g_foc.vbus = hal_read_dc_bus();
    g_foc.theta_e = hal_get_electrical_angle_rad();

    // if (hal_fault_active() || g_trip_fault) {
    //     hal_force_pwm_off();
    //     pi_reset((PIController *)&g_foc.pi_d);
    //     pi_reset((PIController *)&g_foc.pi_q);
    // } else {
        FOCOutput o = foc_step((FOCController *)&g_foc);

        if (o.valid) {
            hal_write_pwm(o.duty_a, o.duty_b, o.duty_c);
        } else {
            hal_force_pwm_off();
        }
    // }

    /* Здесь также нужно подтвердить/сбросить флаг прерывания ePWM. */

    
    GpioDataRegs.GPBTOGGLE.bit.GPIO42 = 1; 
EPwm1Regs.ETCLR.bit.INT = 1;
PieCtrlRegs.PIEACK.bit.ACK3 = 1;

}



//========================
//
// End of File
//

