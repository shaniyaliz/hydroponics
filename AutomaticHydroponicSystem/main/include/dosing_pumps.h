#include <Arduino.h>

class dosingPump {
    public:
        /*
        Sets the PWM pin to use for controlling the dosing pump speed.
        */
        dosingPump(int pumpPWM_pin, int flowRate);

        /*
        Attaches the PWM channel. Must be called from app_main after
        initArduino(), not from a global constructor. Returns false (and logs)
        if the LEDC attach fails.
        */
        bool begin();

        /*
        Releases the volume_ml of liquid from the dosing pump.

        *Through testing, we can calculate flow rate per second, we can calculate how long 
        we need to run the pump to dose a certain volume of liquid.*

        Enables the pump for the calculated time and then disables it.
        */
        void dose(int volume_ml);

        /*
        Allows user to set the speed of the dosing pump in percentage PWM (0-100).
        Used during development stage to test different pump speeds.
        */
        void setSpeed(int percentage);

        /*
        Turns on pump for according to time argument. Used for testing
        */
        void runPump(int time_ms);
       
        /*
        Stops the dosing pump from running. Used for testing
        */
        void stopPump(int time_ms);

    private:
        int pumpPWM_pin;
        int percentagePWM;
        int flowRate; 
        bool attached = false;
};