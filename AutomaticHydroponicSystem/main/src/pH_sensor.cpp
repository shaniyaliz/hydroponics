/*
 * pH conversion and calibration are adapted from DFRobot's
 * Gravity: Analog pH Sensor / Meter Kit V2, SKU:SEN0161-V2 (compatible with SEN0169-V2)
 *
 * Copyright 2010 DFRobot Co.Ltd

 * Permission is hereby granted, free of charge, to any person obtaining a copy of this 
 * software and associated documentation files (the "Software"), to deal in the Software without 
 * restriction, including without limitation the rights to use, copy, modify, merge, publish, 
 * distribute, sublicense, and/or sell copies of the Software, and to permit persons to whom the Software 
 * is furnished to do so

 * Licensed under the MIT License.
 * Modified for ESP32-S3 and ADS1115 operation.
 *
 * Original project:
 * https://github.com/DFRobot/DFRobot_PH.git 
 */


#include "../include/pH_sensor.h"
#include <Adafruit_ADS1X15.h> 
#include <math.h>

#if ARDUINO >= 100
#include "Arduino.h"
#else
#include "WProgram.h"
#endif

#include <EEPROM.h>
#include <stdio.h>
#include "esp_log.h"
#include "sdkconfig.h"
#if CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG
#include "driver/usb_serial_jtag.h"
#elif CONFIG_ESP_CONSOLE_UART
#include "driver/uart.h"
#endif

/* Reads one typed byte from whichever port the ESP-IDF console uses, without
 * blocking. Returns -1 if nothing was typed. The port's receive driver is
 * installed on first use; without it nothing ever empties the receive buffer,
 * the monitor's writes time out, and typed text never arrives. */
static int console_read_byte(void)
{
    uint8_t b;
#if CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG
    static bool ready = false;
    if (!ready) {
        usb_serial_jtag_driver_config_t cfg = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
        esp_err_t e = usb_serial_jtag_driver_install(&cfg);
        ready = (e == ESP_OK || e == ESP_ERR_INVALID_STATE);
        ESP_LOGI("PHCAL", "console = USB Serial/JTAG, input driver %s", ready ? "ready" : "FAILED");
        if (!ready) return -1;
    }
    return usb_serial_jtag_read_bytes(&b, 1, 0) == 1 ? b : -1;
#elif CONFIG_ESP_CONSOLE_UART
    const uart_port_t port = (uart_port_t)CONFIG_ESP_CONSOLE_UART_NUM;
    static bool ready = false;
    if (!ready) {
        if (!uart_is_driver_installed(port)) {
            ready = (uart_driver_install(port, 256, 0, 0, NULL, 0) == ESP_OK);
        } else {
            ready = true;
        }
        ESP_LOGI("PHCAL", "console = UART%d, input driver %s", (int)port, ready ? "ready" : "FAILED");
        if (!ready) return -1;
    }
    return uart_read_bytes(port, &b, 1, 0) == 1 ? b : -1;
#else
    ESP_LOGW("PHCAL", "console is not UART or USB Serial/JTAG; trying stdin");
    int ch = getchar();
    if (ch == EOF) { clearerr(stdin); return -1; }
    return ch;
#endif
}

/* Calibration text goes out through the same ESP-IDF console as the ESP_LOG
 * lines (not Arduino's Serial, which is never started in this project). */
namespace {
struct ConsoleOut {
    void print(const __FlashStringHelper *s)   { fputs((const char *)s, stdout); fflush(stdout); }
    void println(const __FlashStringHelper *s) { puts((const char *)s); fflush(stdout); }
    void println()                             { puts(""); fflush(stdout); }
};
ConsoleOut console_out;
}

#define EEPROM_write(address, p) {int i = 0; byte *pp = (byte*)&(p);for(; i < sizeof(p); i++) EEPROM.write(address+i, pp[i]);}
#define EEPROM_read(address, p)  {int i = 0; byte *pp = (byte*)&(p);for(; i < sizeof(p); i++) pp[i]=EEPROM.read(address+i);}

#define PHVALUEADDR 0x00    //the start address of the pH calibration parameters stored in the EEPROM


ph_sensor::ph_sensor(float temperature, uint8_t ADC_output_pin): 
    temp(temperature), 
    output_pin(ADC_output_pin), 
    curr_voltage(1500.0),
    ph_val(7.0),
    acidic_voltage(940.62),
    neutral_voltage(1650)
{}

uint8_t ph_sensor::ADC_init(){
#if PH_USE_ESP32_ADC
    // ESP32 ADC, ~0-3.1 V range (pH 7 is ~1.64 V, so a smaller range would clip).
    analogReadResolution(12);
    analogSetPinAttenuation(PH_ESP32_ADC_GPIO, ADC_11db);
    return 0;
#endif
    if (this->output_pin > 3) {
        return 1;
    }

    bool initialized = (this->ads).begin(0x48);
    if (!initialized) {
        return 1;
    }
    (this->ads).setGain(GAIN_ONE);

    return 0;
}

float ph_sensor::ADC_read(){
#if PH_USE_ESP32_ADC
    // Median of 21 calibrated readings (mV): the ESP32 ADC is noisier than the ADS1115.
    const int N = 21;
    uint32_t s[N];
    for (int i = 0; i < N; i++) {
        s[i] = analogReadMilliVolts(PH_ESP32_ADC_GPIO);
        delay(2);
    }
    for (int i = 1; i < N; i++) {
        uint32_t v = s[i];
        int j = i - 1;
        while (j >= 0 && s[j] > v) { s[j + 1] = s[j]; j--; }
        s[j + 1] = v;
    }
    this->curr_voltage = (float)s[N / 2];
    return this->curr_voltage;
#endif
    // output_pin is the ADS1115 channel (0-3); pH is on AIN1 on the PCB.
    int16_t adc_val = (this->ads).readADC_SingleEnded(this->output_pin);
    float volts = (this->ads).computeVolts(adc_val) * 1000.0f;   // mV
    this->curr_voltage = volts;
    return volts;

    //for debugging with esp32 adc pin (output_pin would be a GPIO instead)
    // float v = analogReadMilliVolts(this->output_pin);
    // this->curr_voltage = v;
    // return v;
    
}

void ph_sensor::ph_init(){
    // Nothing to set up: the probe is read through the ADS1115, not a GPIO.
    // (pinMode(output_pin) here would grab GPIO 0-3 by mistake.)
}

float ph_sensor::read_ph(float temperature){
    float voltage = this->curr_voltage; //current ph in terms of voltage

    float slope = (7.0-4.0)/((this->neutral_voltage-1500.0)/3.0 - (this->acidic_voltage-1500.0)/3.0);  
    float intercept =  7.0 - slope*(this->neutral_voltage-1500.0)/3.0;
    
    float ph = slope*(voltage-1500.0)/3.0+intercept;
    this->ph_val = ph;  
    return ph;
}

float ph_sensor::get_voltage() {
    return this->curr_voltage;
}

bool ph_sensor::within_ph_range(float min_val, float max_val){
    if(this->ph_val >= min_val && this->ph_val <= max_val){
        return true; 
    }
    return false; 
}

bool ph_sensor::too_low(float min_val){
    if(this->ph_val <= min_val){
        return true; 
    }
    return false; 
}

bool ph_sensor::too_high(float max_val){
    if(this->ph_val >= max_val){
        return true; 
    }
    return false; 
}

float ph_sensor::get_acidic(){
    return this->acidic_voltage;
}

float ph_sensor::get_basic(){
    return this->neutral_voltage;
}

//the following code is taken from the DFRobot_PH library
//MIT License 

char* ph_sensor::strupr(char* str) {
    if (str == NULL) return NULL;
    char *ptr = str;
    while (*ptr != '\0') {
        *ptr = toupper((unsigned char)*ptr);
        ptr++;
    }
    return str;
}

void ph_sensor::begin()
{
    EEPROM.begin(32);
    EEPROM_read(PHVALUEADDR, this->neutral_voltage);  //load the neutral (pH = 7.0)voltage of the pH board from the EEPROM
    
    if(EEPROM.read(PHVALUEADDR)==0xFF && EEPROM.read(PHVALUEADDR+1)==0xFF && EEPROM.read(PHVALUEADDR+2)==0xFF && EEPROM.read(PHVALUEADDR+3)==0xFF){
        this->neutral_voltage = 1650;  // new EEPROM, write typical voltage
        EEPROM_write(PHVALUEADDR, this->neutral_voltage);
    }
    EEPROM_read(PHVALUEADDR+4, this->acidic_voltage);//load the acid (pH = 4.0) voltage of the pH board from the EEPROM
    
    if(EEPROM.read(PHVALUEADDR+4)==0xFF && EEPROM.read(PHVALUEADDR+5)==0xFF && EEPROM.read(PHVALUEADDR+6)==0xFF && EEPROM.read(PHVALUEADDR+7)==0xFF){
        this->acidic_voltage = 940.62;  // new EEPROM, write typical voltage
        EEPROM_write(PHVALUEADDR+4, this->acidic_voltage);
    }
}

void ph_sensor::calibration(float voltage, float temperature)
{
    this->curr_voltage = voltage;
    this->temp = temperature;
    if(cmdSerialDataAvailable() > 0){
        phCalibration(cmdParse());  // if received Serial CMD from the serial monitor, enter into the calibration mode
    }
}

void ph_sensor::poll_calibration(float temperature)
{
    if (cmdSerialDataAvailable()) {
        ADC_read();                 // fresh probe voltage for CALPH
        this->temp = temperature;
        ESP_LOGI("PHCAL", "command received: %s", this->_cmdReceivedBuffer);
        phCalibration(cmdParse());
    }
}

// Reads the console (stdin) without blocking; a command ends at Enter (\n or \r).
boolean ph_sensor::cmdSerialDataAvailable()
{
    static unsigned long lastCharTime = 0;
    int c;
    while ((c = console_read_byte()) >= 0) {
        if (millis() - lastCharTime > 2000U) {       // old half-typed text: start over
            this->_cmdReceivedBufferIndex = 0;
        }
        lastCharTime = millis();
        if (c == '\n' || c == '\r') {
            if (this->_cmdReceivedBufferIndex == 0) {
                continue;                              // empty line / second half of \r\n
            }
            this->_cmdReceivedBuffer[this->_cmdReceivedBufferIndex] = '\0';
            this->_cmdReceivedBufferIndex = 0;
            strupr(this->_cmdReceivedBuffer);
            return true;
        }
        if (this->_cmdReceivedBufferIndex < ReceivedBufferLength - 1) {
            this->_cmdReceivedBuffer[this->_cmdReceivedBufferIndex++] = (char)c;
            this->_cmdReceivedBuffer[this->_cmdReceivedBufferIndex] = '\0';
        }
    }
    return false;
}

byte ph_sensor::cmdParse(const char* cmd)
{
    byte modeIndex = 0;
    if(strstr(cmd, "ENTERPH")      != NULL){
        modeIndex = 1;
    }else if(strstr(cmd, "EXITPH") != NULL){
        modeIndex = 3;
    }else if(strstr(cmd, "CALPH")  != NULL){
        modeIndex = 2;
    }
    return modeIndex;
}

byte ph_sensor::cmdParse()
{
    byte modeIndex = 0;
    if(strstr(this->_cmdReceivedBuffer, "ENTERPH")      != NULL){
        modeIndex = 1;
    }else if(strstr(this->_cmdReceivedBuffer, "EXITPH") != NULL){
        modeIndex = 3;
    }else if(strstr(this->_cmdReceivedBuffer, "CALPH")  != NULL){
        modeIndex = 2;
    }
    return modeIndex;
}

void ph_sensor::phCalibration(byte mode)
{
    char *receivedBufferPtr;
    static boolean phCalibrationFinish  = 0;
    static boolean enterCalibrationFlag = 0;
    switch(mode){
        case 0:
        if(enterCalibrationFlag){
            console_out.println(F(">>>Command Error<<<"));
        }
        break;

        case 1:
        enterCalibrationFlag = 1;
        phCalibrationFinish  = 0;
        console_out.println();
        console_out.println(F(">>>Enter PH Calibration Mode<<<"));
        console_out.println(F(">>>Please put the probe into the 4.0 or 7.0 standard buffer solution<<<"));
        console_out.println();
        break;

        case 2:
        if(enterCalibrationFlag){
            if((this->curr_voltage>1470)&&(this->curr_voltage<1830)){        // buffer solution:7.0{
                console_out.println();
                console_out.print(F(">>>Buffer Solution:7.0"));
                this->neutral_voltage =  this->curr_voltage;
                console_out.println(F(",Send EXITPH to Save and Exit<<<"));
                console_out.println();
                phCalibrationFinish = 1;
            }else if((this->curr_voltage>2176)&&(this->curr_voltage<2536)){  //buffer solution:4.0
                console_out.println();
                console_out.print(F(">>>Buffer Solution:4.0"));
                this->acidic_voltage =  this->curr_voltage;
                console_out.println(F(",Send EXITPH to Save and Exit<<<")); 
                console_out.println();
                phCalibrationFinish = 1;
            }else{
                console_out.println();
                console_out.print(F(">>>Buffer Solution Error Try Again<<<"));
                console_out.println();                                    // not buffer solution or faulty operation
                phCalibrationFinish = 0;
            }
        }
        break;

        case 3:
        if(enterCalibrationFlag){
            console_out.println();
            if(phCalibrationFinish){
                if((this->curr_voltage>1470)&&(this->curr_voltage<1830)){
                    EEPROM_write(PHVALUEADDR, this->neutral_voltage);
                    EEPROM.commit();
                }else if((this->curr_voltage>2176)&&(this->curr_voltage<2536)){
                    EEPROM_write(PHVALUEADDR+4, this->acidic_voltage);
                    EEPROM.commit();
                }
                console_out.print(F(">>>Calibration Successful"));
            }else{
                console_out.print(F(">>>Calibration Failed"));
            }
            console_out.println(F(",Exit PH Calibration Mode<<<"));
            console_out.println();
            phCalibrationFinish  = 0;
            enterCalibrationFlag = 0;
        }
        break;
    }
}


