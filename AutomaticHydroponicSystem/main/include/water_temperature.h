//DS18B20 Temperature Sensor
#pragma once
#include <OneWire.h>
#include <DallasTemperature.h>

class WaterTemperatureSensor {
public:
    WaterTemperatureSensor(int dataPin);

    void begin();

    // =======================================================================
    /*
        Always call request -> readTemperature
        When calling readTemperature, make sure to check return val before using temp
    */
    void requestTemperature();
    /*
        returns non-zero vals when error
        0 - success
        1 - conversion not ready
        2 - device is disconnected
    */ 
    uint8_t readTemperatureC(float &temp);
    uint8_t readTemperatureF(float &temp);
    // =======================================================================

private:
    int dataPin;
    OneWire oneWireBus;
    DallasTemperature temperatureSensor;
};