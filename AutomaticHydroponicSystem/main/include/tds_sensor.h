#pragma once

// 1 = read TDS with the ESP32-S3's own ADC instead of the ADS1115.
// Wire J603 pin 1 (TDS_ANALOG) -> TDS_ESP32_ADC_GPIO (must be an ADC1 pin, GPIO1-10).
// 0 = use the ADS1115 (channel given to the constructor).
#define TDS_USE_ESP32_ADC 0
#define TDS_ESP32_ADC_GPIO 6

class TDSSensor {
    public:
        TDSSensor(int adcChannel);
        /*
            Returns 0 on success.
            Returns 1 if the ADC cannot be initialized.
        */
        int init();
        /*
            Returns the sensor output voltage.
            Returns -1 if the measurement fails.
        */
        float readVoltage();
        /*
 
 
            Returns temperature-compensated TDS in ppm.
            Returns -1 if the measurement fails.
        */
        float readTDS(float waterTemperature_C);
        /*
            Converts a sensor voltage (V) to temperature-compensated TDS in ppm
            without touching any ADC. Returns -1 for invalid input.
        */
        float tdsFromVoltage(float voltage, float waterTemperature_C);
        /*
            Returns 0 on successful calibration.
            Returns 1 if calibration fails.
        */
        int calibrate(float knownTDS_ppm, float waterTemperature_C);
        /*
            Returns true if the most recent measurement is within
            the specified acceptable range.
        */
        bool withinRange(float minimumTDS_ppm, float maximumTDS_ppm);
 
 
 
 
    private:
        int adcChannel;
        float sensorVoltage;
        float tdsValue_ppm;
        float calibrationFactor;
 };
 