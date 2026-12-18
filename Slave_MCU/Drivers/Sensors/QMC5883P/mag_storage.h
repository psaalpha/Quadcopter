#ifndef SLAVE_MAG_STORAGE_H
#define SLAVE_MAG_STORAGE_H

typedef struct {
    float offset[3];
    float scale[3];
} MagCalibration;

int mag_calibration_valid(const MagCalibration *cal);
int mag_load(MagCalibration *cal);
int mag_save(const MagCalibration *cal);

#endif
