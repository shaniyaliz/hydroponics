#include "../include/grow_light.h"
#include <Arduino.h>

grow_light::grow_light(int mosfet_pin) {
    this->mosfet_pin = mosfet_pin;
}
void grow_light::light_init(){
    pinMode(mosfet_pin, OUTPUT); //LEDs are on when mosfet_pin is logic high 
}

void grow_light::light_on(){
    digitalWrite(mosfet_pin, HIGH); //Drive gpio connected to mosfet high
}

void grow_light::light_off(){
    digitalWrite(mosfet_pin, LOW); //Drive gpio connected to mosfet low
}

void grow_light::set_on_time(uint8_t target_time){
    this->on_time = target_time; 
}

void grow_light::set_off_time(uint8_t target_time){
    this->off_time = target_time; 
}

