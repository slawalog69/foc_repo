

#include "main.h"
 

Bool hal_fault_active(){

return 0;
}

float hal_get_electrical_angle_rad(){

    return 2.657216493255;
}

void hal_read_currents(float *ia, float *ib){

    *ia =5.48; 
    *ib =5.3;
}

float hal_read_dc_bus(void){


    return 24.2;
}

