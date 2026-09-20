#include "sphinx_data.h"

AltimeterReadings alti_readings = {}; 
MagnetometerReadings mag_readings = {}; 

SphinxData sphinx_data = {
    .raw_alti_readings = &alti_readings, 
    .raw_mag_readings = &mag_readings
}; 
