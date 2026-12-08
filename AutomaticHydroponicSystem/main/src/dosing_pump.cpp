#include "../include/dosing_pumps.h"
#include "esp_log.h"

static const char *TAG = "DOSE";
/*
    Sets the PWM pin to use for controlling the dosing pump speed.
*/
dosingPump::dosingPump(int pumpPWM_pin, int flowRate) {
    this->pumpPWM_pin = pumpPWM_pin;
    this->flowRate = flowRate;
    this->percentagePWM = 50; // Default to 50% speed
    // PWM is attached in begin(), called from app_main after initArduino().
}

bool dosingPump::begin() {
    pinMode(pumpPWM_pin, OUTPUT);
    digitalWrite(pumpPWM_pin, LOW);
    // 20 kHz, 8-bit; all four pumps share one LEDC timer.
    attached = ledcAttach(pumpPWM_pin, 20000, 8);
    if (attached) {
        ledcWrite(pumpPWM_pin, 0);
        ESP_LOGI(TAG, "Dosing pump on GPIO %d ready", pumpPWM_pin);
    } else {
        ESP_LOGE(TAG, "Dosing pump on GPIO %d: ledcAttach FAILED", pumpPWM_pin);
    }
    return attached;
}

/*
    Releases the volume_ml of liquid from the dosing pump.

    Through testing, we can calculate flow rate per second, we can calculate how long 
    we need to run the pump to dose a certain volume of liquid.*

    Enables the pump (PWM pin) for the calculated time and then disables it.
*/
void dosingPump::dose(int volume_ml) {
    int dutyCycle = 255;//(float)(percentagePWM / 100.0) * 255; // Calculate duty cycle based on percentage
    ledcWrite(pumpPWM_pin, dutyCycle); // 75% duty cycle (64 out of 255), 50% duty cycle (128 out of 255), 25% duty cycle (192 out of 255)
    vTaskDelay(pdMS_TO_TICKS((volume_ml / flowRate) * 1000)); // Run for 10 seconds
    ledcWrite(pumpPWM_pin, 0); // 0% duty cycle (off)
}

 /*
    Allows user to set the speed of the dosing pump in percentage PWM (0-100).
    Used during development stage to test different pump speeds.
*/
void dosingPump::setSpeed(int percentage) {
    if (percentage < 0){
        percentagePWM = 0;
    }
    else if (percentage > 100) {
        percentagePWM = 100;
    }
    percentagePWM = percentage; // Ensure percentage is between 0 and 100

}

/*
    Turns on pump for according to time argument. Used for testing
*/
// The pump driver (H-bridge) must not run for long without a break: after every
// DOSING_PUMP_MAX_RUN_S seconds of running the pump rests DOSING_PUMP_REST_S seconds.
// The rest is NOT counted in time_s, so time_s is still the running time (and the mL).
#define DOSING_PUMP_MAX_RUN_S 30
#define DOSING_PUMP_REST_S    10

void dosingPump::runPump(int time_s) {
    int dutyCycle = (float)(percentagePWM / 100.0) * 255; // Calculate duty cycle based on percentage
    if (!attached) {
        ESP_LOGE(TAG, "GPIO %d: pump not attached (begin() missing or failed), not running", pumpPWM_pin);
        return;
    }
    int left = time_s;
    while (left > 0) {
        int chunk = (left > DOSING_PUMP_MAX_RUN_S) ? DOSING_PUMP_MAX_RUN_S : left;
        bool ok = ledcWrite(pumpPWM_pin, dutyCycle);
        ESP_LOGI(TAG, "GPIO %d ON  duty=%d/255 for %d s (%d s left, ledcWrite %s)", pumpPWM_pin, dutyCycle, chunk, left, ok ? "ok" : "FAILED");
        vTaskDelay(pdMS_TO_TICKS(chunk * 1000));
        ledcWrite(pumpPWM_pin, 0);
        ESP_LOGI(TAG, "GPIO %d OFF", pumpPWM_pin);
        left -= chunk;
        if (left > 0) {
            vTaskDelay(pdMS_TO_TICKS(DOSING_PUMP_REST_S * 1000)); // let the H-bridge cool
        }
    }
}

 /*
    Stops the dosing pump from running. Used for testing
*/
void dosingPump::stopPump(int time_s) {
    ledcWrite(pumpPWM_pin, 0); // 0% duty cycle (off)
    vTaskDelay(pdMS_TO_TICKS(time_s * 1000)); // Run for 10 seconds
}

/*
Testing pump directly through PWM pin

        // ledcWrite(10, 255); // 25% duty cycle (64 out of 255), 50% duty cycle (128 out of 255), 75% duty cycle (192 out of 255)
        // vTaskDelay(pdMS_TO_TICKS(10000)); // Run for 10 seconds
        // ledcWrite(10, 0); // Turn off PWM
        // vTaskDelay(pdMS_TO_TICKS(1000)); // Wait for 1 second
*/