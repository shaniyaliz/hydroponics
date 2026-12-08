/*
 * TDS conversion and filtering are adapted from DFRobot's
 * Gravity Analog TDS Sensor SEN0244 example.
 *
 * Copyright DFRobot
 * Licensed under the GNU Lesser General Public License v2.1.
 * Modified for ESP32-S3 and ADS1115 operation.
 *
 * Original project:
 * https://github.com/DFRobot/GravityTDS
 */


#include "../include/tds_sensor.h"
#include <Adafruit_ADS1X15.h> //lib for external adc
#include <Arduino.h>
#include <math.h>

namespace {
//create interface to convert voltage
Adafruit_ADS1115 ads;
//if init found sensor on i2c bus
bool adcInitialized = false;
constexpr uint8_t SAMPLE_COUNT = 30;
//dfrobot example timing of 40ms
constexpr unsigned long SAMPLE_INTERVAL_MS = 40; //each measurement takes 1.2 s
} 

TDSSensor::TDSSensor(int adcChannel) 
    : adcChannel(adcChannel),
      sensorVoltage(-1.0F),
      tdsValue_ppm(-1.0F),
      calibrationFactor(0.89F) { //calibrated to TDS meter: 0.89 * 2149 / 2133.23
}

int TDSSensor::init() {
#if TDS_USE_ESP32_ADC
    // ESP32 ADC, ~0-3.1 V range.
    analogReadResolution(12);
    analogSetPinAttenuation(TDS_ESP32_ADC_GPIO, ADC_11db);
    adcInitialized = true;
    return 0;
#endif
    if (adcChannel < 0 || adcChannel > 3) {
        return 1;
    }

    //start the ADS1115 at address 0x48, used when its ADDR pin is connected to GND.
    adcInitialized = ads.begin(0x48);
    if (!adcInitialized) {
        return 1;
    }

    //pick a +/-4.096 V range
    ads.setGain(GAIN_ONE);
    return 0;
}

//convert sensor voltage into temperature-compensated TDS in ppm.
float TDSSensor::readTDS(float waterTemperature_C) {
    //get new filtered voltage measurement 
    float voltage = readVoltage();
    if (voltage < 0.0F) {
        tdsValue_ppm = -1.0F;
        return -1.0F;
    }
    tdsValue_ppm = tdsFromVoltage(voltage, waterTemperature_C);
    return tdsValue_ppm;
}

//voltage (V) + water temperature -> TDS in ppm, no ADC involved.
float TDSSensor::tdsFromVoltage(float voltage, float waterTemperature_C) {
    if (!isfinite(voltage) || voltage < 0.0F || !isfinite(waterTemperature_C)) {
        return -1.0F;
    }

    // Calculate DFRobot's 2%-per-degree compensation relative to 25 degrees C.
    float compensationCoefficient =
        1.0F + 0.02F * (waterTemperature_C - 25.0F);
    //incase of zero or neg coefft
    if (compensationCoefficient <= 0.0F) {
        return -1.0F;
    }

    //convert volt to equaivalent at 25 deg C
    float compensatedVoltage = voltage / compensationCoefficient;
    //voltage-to-TDS polynomial by DFRobot.
    float uncalibratedTDS =
        133.42F * compensatedVoltage * compensatedVoltage * compensatedVoltage
        - 255.86F * compensatedVoltage * compensatedVoltage
        + 857.39F * compensatedVoltage;

    float ppm = uncalibratedTDS * calibrationFactor;
    if (!isfinite(ppm) || ppm < 0.0F) {
        return -1.0F;
    }
    return ppm;
}

//when tds is already knwon
int TDSSensor::calibrate(float knownTDS_ppm,
                         float waterTemperature_C) {
    if (knownTDS_ppm <= 0.0F || !isfinite(knownTDS_ppm)) {
        return 1;
    }
    float voltage = readVoltage();
    if (voltage < 0.0F || !isfinite(waterTemperature_C)) {
        return 1;
    }

    float coefficient = 1.0F + 0.02F * (waterTemperature_C - 25.0F);
    if (coefficient <= 0.0F) {
        return 1;
    }

    float compensatedVoltage = voltage / coefficient;
    float calculatedTDS =
        133.42F * compensatedVoltage * compensatedVoltage * compensatedVoltage
        - 255.86F * compensatedVoltage * compensatedVoltage
        + 857.39F * compensatedVoltage;

    if (calculatedTDS <= 0.0F || !isfinite(calculatedTDS)) {
        return 1;
    }

    // Scale future readings so this measured solution equals its known TDS value.
    calibrationFactor = knownTDS_ppm / calculatedTDS;
    return 0;
}

float TDSSensor::readVoltage() {
    if (!adcInitialized) {
        return -1.0F;
    }

    int16_t samples[SAMPLE_COUNT];

    for (uint8_t i = 0; i < SAMPLE_COUNT; ++i) {
#if TDS_USE_ESP32_ADC
        samples[i] = (int16_t)analogReadMilliVolts(TDS_ESP32_ADC_GPIO); // mV
#else
        samples[i] = ads.readADC_SingleEnded(adcChannel);
#endif
        delay(SAMPLE_INTERVAL_MS);
    }

    // Sort samples so the median can be selected.
    for (uint8_t i = 1; i < SAMPLE_COUNT; ++i) {
        int16_t current = samples[i];
        int8_t j = static_cast<int8_t>(i) - 1;

        while (j >= 0 && samples[j] > current) {
            samples[j + 1] = samples[j];
            --j;
        }

        samples[j + 1] = current;
    }

    int32_t middleSum =
        static_cast<int32_t>(samples[SAMPLE_COUNT / 2 - 1]) +
        static_cast<int32_t>(samples[SAMPLE_COUNT / 2]);

    int16_t medianReading =
        static_cast<int16_t>(middleSum / 2);

#if TDS_USE_ESP32_ADC
    sensorVoltage = medianReading / 1000.0F; // mV -> V
#else
    sensorVoltage = ads.computeVolts(medianReading);
#endif

    if (!isfinite(sensorVoltage) ||
        sensorVoltage < 0.0F ||
        sensorVoltage > 2.5F) {
        sensorVoltage = -1.0F;
    }

    return sensorVoltage;
}

//check if tds falls in acceptible range
bool TDSSensor::withinRange(float minimumTDS_ppm,
                            float maximumTDS_ppm) {
    return tdsValue_ppm >= 0.0F &&
           minimumTDS_ppm <= maximumTDS_ppm &&
           tdsValue_ppm >= minimumTDS_ppm &&
           tdsValue_ppm <= maximumTDS_ppm;
}