#ifndef ICM40609_ERROR_CODES_H
#define ICM40609_ERROR_CODES_H

typedef enum {
    ICM40609_OK          =  0,
    ICM40609_ERR_BUS     = -1,   /* SPI transfer failed */
    ICM40609_ERR_ID      = -2,   /* WHO_AM_I mismatch */
    ICM40609_ERR_ARG     = -3,
    ICM40609_ERR_VERIFY  = -4,   /* register readback mismatch */
    ICM40609_ERR_BUSY    = -5,   /* DMA transfer in flight */
} icm40609_status_t;

#endif
