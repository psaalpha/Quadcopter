#ifndef SLAVE_QMC5883P_H
#define SLAVE_QMC5883P_H

#include <stdint.h>

typedef enum { MAG_NOT_READY, MAG_NEW, MAG_OVERFLOW, MAG_IO_ERROR } MagResult;

int qmc_init(void);
MagResult qmc_read(int16_t raw[3]);

#endif
