#include <Arduino.h>

class WaterPump {
    public:
       //
       WaterPump(int pwm_pin, int in1_pin, int in2_pin);
       ~WaterPump();
    
       bool begin();
    
       // turn pump on at max speed
       void turnOn();
    
    
       // cut power to pump immediately
       void turnOff();
    
    
       // set precise speed from 0-100
       void setSpeed(int percentage);
    
    
       // return current speed percentage (0-100)
       float getCurrentSpeed() const;
    
    
    private:
       int _pwmPin;
       int _in1Pin;
       int _in2Pin;
        int percentagePWM = 80;
        bool attached = false;
    };
    