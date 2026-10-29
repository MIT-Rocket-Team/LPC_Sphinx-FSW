#ifndef __DRIVERS_H__
#define __DRIVERS_H__

#include <stdint.h>

// control output
struct control_output {
    // computed PID output values
    double thrust;
    double moment;
    double beta_y_rad; 
    double beta_z_rad;  

    uint16_t props_top_pwm; 
    uint16_t props_btm_pwm; 
    uint16_t tvc_y_deg; 
    uint16_t tvc_z_deg; 
}; 

struct system_characteristics {
    double c; 
    double kt; 
    double ktheta; 
    double m; 
}; 


void compute_control_output(struct system_characteristics* chars, struct control_output* output, double beta_y_rad, double beta_z_rad, double thrust, double moment); 

void set_spi_control_buff(struct control_output* output, uint8_t* buff); 

#endif