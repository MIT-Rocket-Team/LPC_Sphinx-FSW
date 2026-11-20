#include "interpolate.h"
#include "config.h"

double interpolate(double desired, double *angles, double *servos)
{
  for(int i=0;i<SERVO_N-1;i++)
  {
    float a1 = angles[i];
    float a2 = angles[i+1];
    if (a2 == a1) continue;   // flat segment in the calibration table: skip, avoids 0/0 = NaN

    if ((desired>=a1 && desired<=a2) ||
        (desired<=a1 && desired>=a2))
    {
      float t = (desired-a1)/(a2-a1);
      return servos[i] + t*(servos[i+1]-servos[i]);
    }
  }
  return servos[0];
}