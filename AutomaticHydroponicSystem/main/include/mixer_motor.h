//mixer motor
#pragma once
class MixerMotor {
    public:
       MixerMotor(int pwmPin);
    
    
       void begin();
       void start();
       void stop();
       void setSpeed(int percent);   // 0–100%
    
    
    private:
       int pwmPin;
    };
    
    