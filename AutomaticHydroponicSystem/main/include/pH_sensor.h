//the calibration code is taken from the DFRobot_PH library and adapted for esp32 and ADS1115 adc 
//DFRobot_PH library is under MIT License

#include <stdbool.h>
#include <Adafruit_ADS1X15.h> 

#if ARDUINO >= 100
#include "Arduino.h"
#else
#include "WProgram.h"
#endif

#define ReceivedBufferLength 10  //length of the Serial CMD buffer

// 1 = read pH with the ESP32-S3's own ADC instead of the ADS1115.
// Wire J1004 pin 1 (PH_ANALOG) -> 10k resistor -> PH_ESP32_ADC_GPIO.
// Must be an ADC1 pin (GPIO1-10) so it keeps working while Wi-Fi is on.
// 0 = use the ADS1115 (channel given to the constructor).
#define PH_USE_ESP32_ADC 0
#define PH_ESP32_ADC_GPIO 5

class ph_sensor {
   public:
       ph_sensor(float temperature, uint8_t ADC_output_pin);

       //*************************************************************************************//
       //                                 ADC functions                                      //


       //initializes adc pins
       //returns 0 if initialization is successful and returns 1 if not
       uint8_t ADC_init();


       //reads the voltage on ADC output pin
       float ADC_read();
//***********************************************************************************//
       //returns 0 if initialization is successful and returns 1 if not
       void ph_init();  
       float get_voltage();
       

       //returns ph value
       //V: voltage read on ADC pin based on values on sensor output pin
       //temperature: ambient temperature
       float read_ph(float temperature);


       //compares the ph read from sensor to min and max acceptable ph values
       //returns true if ph is within range, false otherwise
       //min_val: smallest acceptable ph
       //max_val: largest acceptable ph
       bool within_ph_range(float min_val, float max_val);
      
       //compares the ph read from sensor to min_ph and returns 1 is solution is too acidic and 0 is it is in range
       //ph: current ph of solution
       //min_val: smallest acceptable ph
       bool too_low(float min_val);


       //compares the ph read from sensor to max_ph and returns 1 is solution is too basic and 0 is it is in range
       //ph: current ph of solution
       //max_val: largest acceptable ph
       bool too_high(float max_val);

       void calibration(float voltage, float temperature);

       // Call every ~100 ms from its own task. Reads typed commands (ENTERPH, CALPH,
       // EXITPH) from the console; only touches the ADC when a command arrives.
       void poll_calibration(float temperature);
       void begin();

       float get_acidic(); 
       float get_basic();


   private:
       float temp; //temperature measured from temperature sensor
       uint8_t output_pin; //analog output pin on ph sensor that the external adc reads


       float curr_voltage; //voltage based on adc output
       float ph_val; //current ph value  

       float acidic_voltage;// = 940.62;
       float neutral_voltage;// = 1650;

       Adafruit_ADS1115 ads;

       char _cmdReceivedBuffer[ReceivedBufferLength];  //store the Serial CMD
       byte _cmdReceivedBufferIndex;
       boolean cmdSerialDataAvailable();
       void phCalibration(byte mode); // calibration process, wirte key parameters to EEPROM
       byte cmdParse(const char* cmd);
       byte cmdParse();
    char* strupr(char* str);
};
