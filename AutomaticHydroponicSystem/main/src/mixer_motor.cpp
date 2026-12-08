#include "../include/mixer_motor.h"
//pinMode(), analogWrite(), constrain(), and map().
#include <Arduino.h>

MixerMotor::MixerMotor(int pwmPin) 
    : pwmPin(pwmPin) {
}

void MixerMotor::begin() {
    //sends PWM to the MOSFET board.
    pinMode(pwmPin, OUTPUT);
    analogWriteResolution(pwmPin, 8);
    analogWriteFrequency(pwmPin, 1000);
    stop();
}

void MixerMotor::start() {
    setSpeed(50);
}

void MixerMotor::stop() {
    setSpeed(0);
}

void MixerMotor::setSpeed(int percent) {
    percent = constrain(percent, 0, 50);

    //Convert percent into the 8-bit 0-255 range used by analogWrite().
    int pwmValue = map(percent, 0, 100, 0, 255);
    //Output PWM to the MOSFET controller
    analogWrite(pwmPin, pwmValue);
}
