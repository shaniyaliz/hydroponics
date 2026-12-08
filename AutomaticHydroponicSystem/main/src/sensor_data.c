#include <stdint.h>
#include <stdbool.h>
#include "../include/sensor_data.h"

float water_temp;
float water_level;
float pH_level;
float TDS_level;
float water_flow;
float LED_status;
bool got_water_temp = false;
bool got_water_level = false;
bool got_pH = false;
bool got_TDS = false;
bool got_water_flow = false;

void set_water_level(float val) {
    water_level = val;
    got_water_level = true;
}

float get_water_level() {
    return water_level;
}

bool water_level_valid() {
    return got_water_level;
}

void set_water_temp(float val) {
    water_temp = val;
    got_water_temp = true;
}

float get_water_temp() {
    return water_temp;
}

bool water_temp_valid() {
    return got_water_temp;
}

void set_pH(float val) {
    pH_level = val;
    got_pH = true;
}

float get_pH() {
    return pH_level;
}

bool pH_valid() {
    return got_pH;
}

void set_TDS(float val) {
    TDS_level = val;
    got_TDS = true;
}

float get_TDS() {
    return TDS_level;
}

bool TDS_valid() {
    return got_TDS;
}

void set_water_flow(float val) {
    water_flow = val;
    got_water_flow = true;
}

float get_water_flow() {
    return water_flow;
}

bool water_flow_valid() {
    return got_water_flow;
}