#include "drivers.h"
#include <math.h>

#define SERVO_N 32

double Y_servo[SERVO_N] = {
99,99,99,99,99,99,99,99,96,93,90,87,85,102,103,105,
106,107,108,99,99,89,93,95,101,103,109,104,102,100,93,90};

double Y_angle[SERVO_N] = {
1,1,1,2,1,1,2,2,-1,-4,-7,-10,-12,4,6,8,
9,10,11,1,8,-8,-5,-3,3,6,15,9,7,4,-5,-8};

double Z_servo[SERVO_N] = {
107,110,113,116,103,99,96,93,107,107,107,107,107,107,107,107,
107,107,107,109,112,97,101,103,109,112,97,99,102,104,110,112};

double Z_angle[SERVO_N] = {
0,5,9,13,-2,-6,-9,-11,0,1,1,3,2,1,1,1,
1,1,2,3,1,-8,-6,-4,3,7,-8,-7,-5,-2,4,10};

// ==================================================
double interpolate(double desired, double *angles, double *servos)
{
  for(int i=0;i<SERVO_N-1;i++)
  {
    float a1 = angles[i];
    float a2 = angles[i+1];

    if ((desired>=a1 && desired<=a2) ||
        (desired<=a1 && desired>=a2))
    {
      float t = (desired-a1)/(a2-a1);
      return servos[i] + t*(servos[i+1]-servos[i]);
    }
  }
  return servos[0];
}

void compute_control_output(struct system_characteristics* chars, struct control_output* output, double beta_y_rad, double beta_z_rad, double thrust, double moment) {

    double Y_OFFSET = 0; 
    double Z_OFFSET = 0; 



    double top_pwm = sqrt(thrust / chars->kt + 1.0 / (1+chars->c) * moment / chars->ktheta) + 1000; 
    double bottom_pwm = sqrt(thrust / chars->kt - chars->c / (1+chars->c) * moment / chars->ktheta) + 1000; 

    output->moment = moment; 
    output->thrust = thrust; 
    output->beta_y_rad = beta_y_rad; 
    output->beta_z_rad = beta_z_rad; 

    

    output->props_top_pwm = (uint16_t) top_pwm; 
    output->props_btm_pwm = (uint16_t) bottom_pwm; 
    output->tvc_y_deg = interpolate(beta_y_rad, Y_angle, Y_servo) + Y_OFFSET; // (uint16_t) (beta_y_rad * 180.0 / 3.14 + 90) + Y_OFFSET; 
    output->tvc_z_deg = interpolate(beta_z_rad, Z_angle, Z_servo) + Z_OFFSET; // (uint16_t) (beta_z_rad * 180.0 / 3.14 + 90) + Z_OFFSET; 
}

void set_spi_control_buff(struct control_output* output, uint8_t* buff) {
    buff[0] = 0x42; 
    // convert [1000, 2500] -> [0, 255]
    buff[1] = 0; // (uint8_t)((uint32_t)(output->props_top_pwm - 1000) * 255 / 750.0);
    buff[2] = 0; // (uint8_t)((uint32_t)(output->props_btm_pwm - 1000) * 255 / 750.0);
    // TODO: TVC scaling might be different 
    buff[3] = output->tvc_y_deg; 
    buff[4] = output->tvc_z_deg; 
}