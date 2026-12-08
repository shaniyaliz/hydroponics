#include "../include/water_temperature.h"

WaterTemperatureSensor::WaterTemperatureSensor(int dataPin)
    : dataPin(dataPin),
        oneWireBus(dataPin),
        temperatureSensor(&oneWireBus) {
    }

void WaterTemperatureSensor::begin() {
    temperatureSensor.begin(); //search bus and prep the attached sensor

    // watch dog issue -- don't wait till conversion is done
    temperatureSensor.setWaitForConversion(false);
}

void WaterTemperatureSensor::requestTemperature() {
    temperatureSensor.requestTemperatures();
}

uint8_t WaterTemperatureSensor::readTemperatureC(float &temp) {
    bool read_ready = temperatureSensor.isConversionComplete();
    if (read_ready) {
        temp = temperatureSensor.getTempCByIndex(0);
        if (temp == DEVICE_DISCONNECTED_C) {
            return 2;
        } else {
            return 0;
        }
    }
    else {
        return 1;
    }
}

uint8_t WaterTemperatureSensor::readTemperatureF(float &temp) { 
    bool read_ready = temperatureSensor.isConversionComplete();
    if (read_ready) {
        temp = temperatureSensor.getTempCByIndex(0);
        if (temp == DEVICE_DISCONNECTED_C) {
            return 2;
        } else {
            temp = temp * 9.0F / 5.0F + 32.0F;
            return 0;
        }
    }
    else {
        return 1;
    }
}