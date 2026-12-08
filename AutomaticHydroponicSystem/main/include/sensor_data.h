#ifndef SENSOR_DATA_H
#define SENSOR_DATA_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

void set_water_level(float val);
float get_water_level();
bool water_level_valid();

void set_pH(float val);
float get_pH();
bool pH_valid();

void set_water_temp(float val);
float get_water_temp();
bool water_temp_valid();

void set_TDS(float val);
float get_TDS();
bool TDS_valid();

void set_water_flow(float val);
float get_water_flow();
bool water_flow_valid();

#ifdef __cplusplus
}
#endif

#endif