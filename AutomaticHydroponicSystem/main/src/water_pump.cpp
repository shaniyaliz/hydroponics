#include "../include/water_pump.h"
#include "esp_log.h"
#include <algorithm>

static const char* TAG = "WaterPump";

WaterPump::WaterPump(int pwm_pin,
                       int in1_pin,
                       int in2_pin)
    : _pwmPin(pwm_pin)
    , _in1Pin(in1_pin)
    , _in2Pin(in2_pin)
{}

    WaterPump::~WaterPump() {
    // end();
}

bool WaterPump::begin() {
    pinMode(_in1Pin, OUTPUT);
    digitalWrite(_in1Pin, HIGH);
    pinMode(_in2Pin, OUTPUT);
    digitalWrite(_in2Pin, LOW);

    pinMode(_pwmPin, OUTPUT);
    digitalWrite(_pwmPin, LOW);
    attached = ledcAttach(_pwmPin, 20000, 8);
    if (attached) {
        ledcWrite(_pwmPin, 0);
        ESP_LOGI(TAG, "Water pump on GPIO %d ready", _pwmPin);
    } else {
        ESP_LOGE(TAG, "Water pump on GPIO %d: ledcAttach FAILED", _pwmPin);
        return false;
    }

    ESP_LOGI(TAG, "Water pump initialised");
    return true;
}


void WaterPump::setSpeed(int percentage) {
    if (percentage < 0){
        percentagePWM = 0;
    }
    else if (percentage > 80) {
        percentagePWM = 80; // max is 80%
    }
    percentagePWM = percentage; // Ensure percentage is between 0 and 100

}

void WaterPump::turnOn()  {
    int dutyCycle = (float)(percentagePWM / 100.0) * 255; // Calculate duty cycle based on percentage
    if (!attached) {
        ESP_LOGE(TAG, "GPIO %d: pump not attached (begin() missing or failed), not running", _pwmPin);
        return;
    }
    bool ok = ledcWrite(_pwmPin, dutyCycle);
    ESP_LOGI(TAG, "GPIO %d ON  duty=%d/255 for (ledcWrite %s)", _pwmPin, dutyCycle, ok ? "ok" : "FAILED");
}
void WaterPump::turnOff() {
    ledcWrite(_pwmPin, 0); // 0% duty cycle (off)
}
float WaterPump::getCurrentSpeed() const { return percentagePWM; }