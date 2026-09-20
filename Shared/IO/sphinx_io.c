#include "sphinx_io.h"

void sphinx_io_init(SphinxIO *sphinx_io_inst) {
    sphinx_io_inst->altimeter_init(); 
    sphinx_io_inst->altimeter_tof_init(); 
    // TODO: bring-up logging -- capture this return code and report it over USART1,
    // so a miswired magnetometer is distinguishable from a working one
    sphinx_io_inst->magnetometer_init(); 
}