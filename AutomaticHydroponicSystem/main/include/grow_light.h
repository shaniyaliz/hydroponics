#include <cstdint>
class grow_light {
    public:
        grow_light(int mosfet_pin);
 
 
        //initializes LEDs, configuring timers and pins
        void light_init();
 
 
        //turns grow light on, accessing private time variable to determine the length for which the light is on
        void light_on();
 
 
        //turns light off
        void light_off();
 
 
        //configures the length of time for which the lights stay on (in hours)
        void set_on_time(uint8_t target_time);

        //configures the length of time for which the lights stay off (in hours)
        void set_off_time(uint8_t target_time);
 
        
 
    private:
        uint8_t on_time = 16;
        uint8_t off_time = 8;
        int mosfet_pin; 
 };
 