#include "sphinx_io.h"

void sphinx_io_init(SphinxIO *sphinx_io_inst) {
    // added if statement to remove errors form any systems that arent provided
    if (sphinx_io_inst->baro_init) sphinx_io_inst->baro_init(); 
    if (sphinx_io_inst->tof_init) sphinx_io_inst->tof_init(); 
    
    if (sphinx_io_inst->imu_init) sphinx_io_inst->imu_init();
    if (sphinx_io_inst->magn_init) sphinx_io_inst->magn_init();
    if (sphinx_io_inst->gps_init) sphinx_io_inst->gps_init();

    if (sphinx_io_inst->radio_init) sphinx_io_inst->radio_init();
}