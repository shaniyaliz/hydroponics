/*
 * SPDX-FileCopyrightText: 2010-2022 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: CC0-1.0
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <inttypes.h>
#include <EEPROM.h>
#include "sdkconfig.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_chip_info.h"
#include "esp_flash.h"
#include "esp_system.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "Arduino.h"
#include "include/dosing_pumps.h"
#include "include/grow_light.h"
#include "include/mixer_motor.h"
#include "include/pH_sensor.h"
#include "include/tds_sensor.h"
#include "include/water_level.h"
#include "include/water_pump.h"
#include "include/water_temperature.h"
#include "esp_camera.h"
#include <Wire.h>
#include "nvs_flash.h"
#include <stdint.h>
#include <math.h>
#include <cmath>
#include <QuickPID.h>

#include "include/wifi.h"
#include "esp_timer.h"
#include "include/sensor_data.h"
#include "include/hydro_config.h"
#include "include/hydro_mqtt.h"

#define GROWLIGHT1_PIN 40 // LIGHT1 -> Q501 -> J501
#define GROWLIGHT2_PIN 39 // LIGHT2 -> Q502 -> J502
#define WATERTEMP_PIN 4
#define PH_ADC_CHANNEL 1 // pH probe -> ADS1115 AIN1 (I2C on GPIO8/9)
#define I2C_SDA_PIN 8
#define I2C_SCL_PIN 9
#define TDS_ADC_CHANNEL 0
#define NUTRIENT_PIN 11 // NUTRIENT_EN -> J703

#define DILUTE_PIN 10 // DILUTE_EN -> J704
#define PHUP_PIN 13   // pH+_EN -> J701
#define PHDOWN_PIN 12 // pH-_EN -> J702

// 1 = ONLY run the dosing pump test (no sensors, Wi-Fi, MQTT or tasks).
// Each pump runs alone for 5 s, then 3 s all off, repeating forever.
// Set back to 0 for normal operation.
// #define DOSING_TEST_ONLY 1
#define DOSING_ML 0

// 1 = ONLY read and print pH and TDS every 2 s (no pumps, mixer, lights,
// Wi-Fi, MQTT or control tasks). Uses 25 C for temperature compensation.
// pH calibration (ENTERPH / CALPH / EXITPH) still works. Set to 0 for normal operation.
#define SENSOR_READ_ONLY 0
#define SENSOR_READ_PERIOD_MS 2000
#define SENSOR_READ_TEMP_C 25.0f

// 0 = run everything (sensors, dosing, pumps, lights) WITHOUT Wi-Fi or MQTT.
// Dosing starts right away instead of waiting for Wi-Fi, using the pH/TDS
// ranges saved in flash (or the defaults). Every measurement also prints a
//   DATA,<seconds since boot>,<temp C>,<TDS ppm>,<pH>
// line on the serial monitor for data collection. 1 = normal (Wi-Fi on).
#define USE_WIFI 1

// 1 = TDS mixing test ONLY: mixer 3 min -> read temperature + TDS -> wait 1 min,
// over and over. No dosing, water pump, lights, camera or pH. Each reading prints
//   TDSDATA,<seconds since boot>,<temp C>,<TDS ppm>
// (tools/log_data.py saves it over USB) and, with USE_WIFI 1, is also sent over
// MQTT as a "tds_test" event on hydro/<id>/events (tools/log_data_wifi.py saves
// it over Wi-Fi). Set to 0 for normal operation.
#define TDS_MIX_TEST 0
#define TDS_TEST_MIX_MS (3UL * 60UL * 1000UL)  // mixer running time before each reading
#define TDS_TEST_WAIT_MS (1UL * 60UL * 1000UL) // wait after each reading

// TEMPORARY, for testing the camera request only. 1 = ask the camera for a
// picture every 30 s (first one 10 s after boot) WITHOUT waiting for the
// pumps/mixer to stop, so you can check the request -> picture -> done flow.
// Set back to 0 for normal operation (pictures only while motors are off,
// every CONFIG_HYDRO_CAMERA_PERIOD_S).
#define CAMERA_TEST_IGNORE_MOTORS 0

#define PUMP_IN2 45
#define PUMP_EN 47
#define PUMP_IN1 48

#define WATER_LEVEL_PIN_TX 17
#define WATER_LEVEL_PIN_RX 18

static const char *TAG = "SENSOR";
static void ads1115_diagnose(void) __attribute__((unused)); // unused while the ESP32 ADC is used

extern float water_level;
// extern SemaphoreHandle_t socket_task_ready;
extern bool socket_task_ready;

#define PUMP_FLOW_RATE 100      // mL/s
HardwareSerial sensorSerial(1); // global, UART1

dosingPump nutrientPump(NUTRIENT_PIN, PUMP_FLOW_RATE); // PWM pin 11, flow rate 100 mL/s
dosingPump pHupPump(PHUP_PIN, PUMP_FLOW_RATE);         // PWM pin 13, flow rate 100 mL/s
dosingPump pHdownPump(PHDOWN_PIN, PUMP_FLOW_RATE);     // PWM pin 12, flow rate 100 mL/s
dosingPump dilutePump(DILUTE_PIN, PUMP_FLOW_RATE);     // PWM pin 10, flow rate 100 mL//s

grow_light growLight1(GROWLIGHT1_PIN); // GPIO pin 40
grow_light growLight2(GROWLIGHT2_PIN); // GPIO pin 39

ph_sensor ph_sensor(25.0, PH_ADC_CHANNEL); // temperature 25C, ADS1115 AIN1

TDSSensor tds_sensor(TDS_ADC_CHANNEL); // ADC Pin2s
MixerMotor mixerMotor(41);             // GPIO pin 41

WaterPump waterPump(PUMP_EN, PUMP_IN1, PUMP_IN2); // GPIOs: IN1=48, IN2=45, EN=47, PWM channel 0, 500Hz, 10-bit resolution

UltrasonicA02YYUW waterLevel_sensor(sensorSerial, WATER_LEVEL_PIN_RX, WATER_LEVEL_PIN_TX); // RX=18, TX=17

WaterTemperatureSensor waterTemperature_sensor(WATERTEMP_PIN); // GPIO pin 4

/*
 * Fixed timings. These are deliberately NOT settable from the app; only the
 * pH/TDS target ranges come from the server (include/hydro_config.h).
 *
 * TODO: these are SHORT TEST TIMINGS. Change them back to the real values in
 * the comments (2 days, 5 min, 30 min, 16 hrs, 8 hrs) before the demo / final
 * build. With the test values the water pump holds the motor lock half the
 * time, so a camera picture may wait up to CAMERA_LOCK_WAIT_MS and then be
 * skipped (with a warning); with the real values the lock is free most of
 * the time.
 */
#define WATER_CON_PERIOD 1000 * 60 * 1    // 1000 * 60 * 60 * 24 * 2     // 2 days
#define WATER_PUMP_ON 1000 * 60 * 0.5     // 1000 * 60 * 5               // 5 mins
#define WATER_PUMP_PERIOD 1000 * 60 * 1   // 1000 * 60 * 30              // 30 mins
#define GROW_LIGHT_ON_TIME 1000 * 60 * 1  // 1000 * 60 * 60 * 16         // 16 hrs
#define GROW_LIGHT_OFF_TIME 1000 * 60 * 1 // 1000 * 60 * 60 * 8          // 8 hrs
#define ONE_MIN 1000 * 60
#define TWO_MINS 1000 * 60 * 2
#define TDS_KP 0
#define TDS_KI 0
#define INIT_DOSING_PUMP_TIME 8 // seconds (runPump takes seconds)
#define INIT_DILUTE_PUMP_TIME 15 // seconds: dilute pump runs this long once at boot to fill its tube (0 = off)

const int MAX_DOSAGE = 10;
const int DOSE_TIME = 10;
const int DOSE_SPEED = 100;
const int WAIT_TIME = 3000;  // ms
const int MIXER_TIME = 3000; // ms

/*
 * Task structure (FreeRTOS: higher number = higher priority)
 *   6  water_condition   highest: mixes, reads TDS then pH, doses TDS then pH back
 *                        into range, checks again. Holds water_condition_lock for
 *                        the whole cycle, so the water pump cannot run meanwhile.
 *   5  water_pump        toggles the water pump, reads water level (+ flow);
 *                        waits for water_condition_lock first
 *   3  growlight         light schedule; asks camera_task for a picture right
 *                        after lights on and right before lights off
 *   3  camera            asks the camera board for pictures (motors paused)
 *   2  wireless          sends events, alerts, logs and sensor data
 *                        (wireless_task in src/hydro_mqtt.c)
 */
#define WATER_PUMP_TASK_PRIO 5
#define WATER_CONDITION_TASK_PRIO 6
#define GROWLIGHT_TASK_PRIO 3
#define CAMERA_TASK_PRIO 3

static void water_condition_task(void *arg);

/* pH calibration console: checks for typed ENTERPH / CALPH / EXITPH about 10 times a second. */
static void ph_cal_task(void *arg)
{
    ESP_LOGI(TAG, "pH calibration: type ENTERPH then Enter (CALPH, then EXITPH to save)");
    while (true) {
        ph_sensor.poll_calibration(25.0f);
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}
static void water_pump_task(void *arg);
static void growlight_task(void *arg);
static void camera_task(void *arg);

static TaskHandle_t camera_task_handle = NULL;
// Given by camera_task after every picture attempt, so growlight_task can
// keep the lights on until the "lights off" picture is taken.
static SemaphoreHandle_t camera_shot_done = NULL;

/* Motor lock (a mutex). Held by whoever is running a motor: the water pump
 * task while the pump is on, the water condition task while a dosing pump or
 * the mixer runs, and the camera task while the camera takes a picture. So no
 * two motors run at once and the camera never draws current at the same time
 * as a pump or the mixer. It's a mutex (not a plain semaphore) so a lower-
 * priority task holding it is boosted and can't be starved mid-dose.
 * Only held while something is actually running, never during settle waits. */
SemaphoreHandle_t controling_water = NULL;

// The water level sensor (UART) is read from two tasks; this keeps them apart.
static SemaphoreHandle_t water_level_lock = NULL;

/* Held by water_condition_task for its WHOLE cycle (mix, measure, dose, measure).
 * The water pump task takes it before it does anything, so the pump never runs
 * while the water is being mixed, measured or dosed, and a pump that is already
 * running makes the water condition task wait until it is off. A mutex, so a
 * task that holds it while a higher-priority one waits is boosted. Lock order is
 * always water_condition_lock first, then controling_water (the motor lock). */
static SemaphoreHandle_t water_condition_lock = NULL;

static inline void motors_lock(void) { xSemaphoreTake(controling_water, portMAX_DELAY); }
static inline void motors_unlock(void) { xSemaphoreGive(controling_water); }

// Log locally and (if CONFIG_HYDRO_SEND_LOGS is on) send to the server.
#define HLOG(fmt, ...)                       \
    do                                       \
    {                                        \
        ESP_LOGI(TAG, fmt, ##__VA_ARGS__);   \
        hydro_mqtt_logf(fmt, ##__VA_ARGS__); \
    } while (0)
// static uint8_t take_pic(uint8_t task_num);

// PID Controller
float Setpoint_TDS_Low = 700;   // or what the user configures it to be
float Setpoint_TDS_High = 1100; // or what the user configures it to be
float Input_TDS;
float Output_TDS;

QuickPID TDS_PID_HIGH(&Input_TDS, &Output_TDS, &Setpoint_TDS_Low);
QuickPID TDS_PID_LOW(&Input_TDS, &Output_TDS, &Setpoint_TDS_High);

static void PID_Init()
{
    TDS_PID_HIGH.SetTunings(TDS_KP, TDS_KI, 0);
    TDS_PID_LOW.SetTunings(TDS_KP, TDS_KI, 0);

    TDS_PID_HIGH.SetMode(TDS_PID_HIGH.Control::automatic);
    TDS_PID_LOW.SetMode(TDS_PID_LOW.Control::automatic);
}

/* Run one dose on a dosing pump and report it to the server. */
static void run_dose(dosingPump &pump, const char *name)
{
    int32_t ms = DOSE_TIME;
    pump.setSpeed(DOSE_SPEED);
    pump.runPump(ms);
    char extra[64];
    snprintf(extra, sizeof(extra), "\"pump\":\"%s\",\"ms\":%ld", name, (long)ms);
    hydro_mqtt_event("dose", extra);
}

/* ===== pH CONTROL BEGIN ====================================================
 * Dosing amounts come from ALL the titration measurements (5 mL plant food in
 * 1 L of water,
 * redone with a 1 US gallon tank: pH 3.34-8.02), stored as lookup tables below:
 *
 *   U(pH) = cumulative mL of pH-UP   per litre of water needed to reach pH
 *   W(pH) = cumulative mL of pH-DOWN per litre of water needed to reach pH
 *
 *   pH up   (to > from):  mL = V * ( U(to)   - U(from) )
 *   pH down (to < from):  mL = V * ( W(from) - W(to)   )
 *
 * This is a gain-scheduled controller: the model gives the exact dose for a pH
 * move, so the effective gain changes with the current pH (the buffer curve),
 * plus an integral-style trim that learns, after every dose, how far the real
 * tank is from the model (see ph_trim_up / ph_trim_down).
 *
 * Flow (ph_control): in the band -> do nothing. Out of the band -> dose towards
 * the optimal pH (mean of band min and max), mix, wait, measure again, repeat
 * until the reading is back inside the band (it does not have to hit optimal).
 */
#define TANK_VOLUME_L 6.0f         // the water tank, in litres. Change it here.
#define PH_RESERVOIR_L TANK_VOLUME_L  // litres the pH model doses for
#define PUMP_S_PER_ML 5.0f  // dosing pump: 5 s of running = 1 mL
#define PH_MODEL_MIN 3.34f  // range the titration tests cover
#define PH_MODEL_MAX 8.02f
#define PH_DOSE_FRACTION 0.8f    // each dose aims this fraction of the way to optimal (1.0 = all the way)
#define PH_MAX_STEP 0.5f         // never dose for more than this pH change at once
#define PH_LEARN_MIN_DELTA 0.10f // only learn from pH moves at least this big (probe noise)
#define PH_TRIM_RATE 0.5f        // 0..1, how fast the trim follows the measured error
#define PH_TRIM_MIN 0.3f
#define PH_TRIM_MAX 3.0f
#define PH_SENSOR_MIN_VALID 2.0f // readings outside this are treated as a sensor fault, no dosing
#define PH_SENSOR_MAX_VALID 12.0f

// SAFETY LIMIT: most pH-up + pH-down liquid (both together) that may be dosed per
// window. When it is used up, pH dosing stops (and a warning is sent) until the
// window restarts. It scales with the tank: 200 mL per litre of tank water, so
// the old 200 mL (for a 1 L tank) becomes 200 x TANK_VOLUME_L (6 L: 1200 mL).
#define PH_MAX_DOSE_ML_PER_L 200.0f
#define PH_MAX_TOTAL_DOSE_ML (PH_MAX_DOSE_ML_PER_L * TANK_VOLUME_L)
#define PH_DOSE_WINDOW_HOURS 24 // budget resets this often; 0 = never (only a reboot resets it)

// Dose multipliers learned at runtime (1.0 = model is exact). Not saved over reboot.
static float ph_trim_up = 1.0f;
static float ph_trim_down = 1.0f;

// Safety budget: total pH-up + pH-down dosed in the current window (RAM only,
// so a reboot also resets it).
static float ph_dosed_ml = 0.0f;
static TickType_t ph_window_start = 0;
static bool ph_window_started = false;

/* mL still allowed in this window (restarts the window when it has elapsed). */
static float ph_dose_budget_left(void)
{
    TickType_t now = xTaskGetTickCount();
#if PH_DOSE_WINDOW_HOURS > 0
    if (ph_window_started &&
        (TickType_t)(now - ph_window_start) >= pdMS_TO_TICKS(PH_DOSE_WINDOW_HOURS * 3600UL * 1000UL))
    {
        ph_window_started = false;
    }
#endif
    if (!ph_window_started)
    {
        ph_window_started = true;
        ph_window_start = now;
        ph_dosed_ml = 0.0f;
    }
    float left = PH_MAX_TOTAL_DOSE_ML - ph_dosed_ml;
    return left > 0.0f ? left : 0.0f;
}

static inline float ph_clampf(float v, float lo, float hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

/* Measured titration curves: {pH, cumulative mL per litre}. One entry per reading
 * in the test; between two neighbouring readings the dose is linearly
 * interpolated, so no curve fit smooths the measurements away.
 *
 * Source: the automated data collection run of 2026-12-06 (1 US gallon = 3.785 L
 * of water + plant food, every reading taken after 1 minute of mixing). "Per litre"
 * means per litre of the STARTING water: mL = (cumulative mL dosed) / 3.785, not
 * divided by the volume the tank grew to. The pH values are as read by
 * read_ph_now() (probe + 0.15), the same as the controller sees.
 *
 *   - pH UP: the run from 3.34 to 8.02 (every reading, 19 doses).
 *   - pH DOWN: the run from 8.02 down to 3.45 (every reading, 27 doses). It is
 *     anchored at the bottom with the earlier 3.51 -> 3.34 dose (2.008 mL/L), so
 *     the table starts at pH 3.34 with 0 mL like the pH UP table.
 */
typedef struct
{
    float ph;
    float ml; // cumulative mL per litre
} ph_point_t;

/* U(pH): pH-up run, 0 mL at pH 3.34 */
static const ph_point_t PH_UP_TABLE[] = {
    {3.34f, 0.00f},
    {3.56f, 2.01f},
    {3.99f, 4.02f},
    {4.58f, 6.02f},
    {4.85f, 7.03f},
    {5.21f, 8.03f},
    {5.58f, 9.04f},
    {5.86f, 10.04f},
    {6.04f, 11.04f},
    {6.30f, 13.05f},
    {6.49f, 15.06f},
    {6.64f, 17.07f},
    {6.79f, 19.08f},
    {6.91f, 21.08f},
    {7.03f, 23.09f},
    {7.19f, 26.10f},
    {7.36f, 29.11f},
    {7.54f, 32.13f},
    {7.75f, 35.14f},
    {8.02f, 38.15f},
};

/* W(pH): built from the pH-down readings, 0 mL at pH 3.34. W(from) - W(to) is
 * the pH-down needed to go from `from` down to `to`. */
static const ph_point_t PH_DOWN_TABLE[] = {
    {3.34f, 0.00f},
    {3.45f, 0.50f},
    {3.53f, 2.51f},
    {3.61f, 4.52f},
    {3.71f, 6.53f},
    {3.91f, 8.53f},
    {4.14f, 10.54f},
    {4.39f, 12.55f},
    {4.69f, 14.56f},
    {5.11f, 17.57f},
    {5.49f, 20.58f},
    {5.76f, 23.59f},
    {5.93f, 26.61f},
    {6.12f, 29.62f},
    {6.27f, 32.63f},
    {6.36f, 34.64f},
    {6.49f, 36.64f},
    {6.56f, 38.65f},
    {6.67f, 40.66f},
    {6.78f, 42.67f},
    {6.94f, 44.68f},
    {7.06f, 45.68f},
    {7.14f, 46.68f},
    {7.27f, 47.69f},
    {7.40f, 48.69f},
    {7.58f, 49.70f},
    {7.71f, 50.70f},
    {8.02f, 51.70f},
};

/* Linear interpolation in a table sorted by rising pH; clamps at both ends. */
static float ph_interp(const ph_point_t *t, size_t n, float ph)
{
    if (ph <= t[0].ph)
    {
        return t[0].ml;
    }
    for (size_t i = 1; i < n; i++)
    {
        if (ph <= t[i].ph)
        {
            float frac = (ph - t[i - 1].ph) / (t[i].ph - t[i - 1].ph);
            return t[i - 1].ml + frac * (t[i].ml - t[i - 1].ml);
        }
    }
    return t[n - 1].ml;
}

/* U(pH): mL of pH-up per litre, cumulative */
static float ph_up_curve(float ph)
{
    return ph_interp(PH_UP_TABLE, sizeof(PH_UP_TABLE) / sizeof(PH_UP_TABLE[0]), ph);
}

/* W(pH): mL of pH-down per litre, cumulative */
static float ph_down_curve(float ph)
{
    return ph_interp(PH_DOWN_TABLE, sizeof(PH_DOWN_TABLE) / sizeof(PH_DOWN_TABLE[0]), ph);
}

/* Reagent (mL) to move volume_l litres from `from` to `to`.
 * Positive = pH up, negative = pH down, 0 = nothing to do. */
static float ph_model_dose_ml(float from, float to, float volume_l)
{
    from = ph_clampf(from, PH_MODEL_MIN, PH_MODEL_MAX);
    to = ph_clampf(to, PH_MODEL_MIN, PH_MODEL_MAX);
    if (to > from)
    {
        return volume_l * (ph_up_curve(to) - ph_up_curve(from));
    }
    else if (to < from)
    {
        return -volume_l * (ph_down_curve(from) - ph_down_curve(to));
    }
    return 0.0f;
}

/* pH the titration model predicts after adding `ml` of pH-up (up) or pH-down,
 * starting at `from`: the inverse of ph_model_dose_ml, found by bisection (the
 * curves only ever rise). Stays inside the tested range [PH_MODEL_MIN, PH_MODEL_MAX]. */
static float ph_model_expected(float from, float ml, bool up, float volume_l)
{
    from = ph_clampf(from, PH_MODEL_MIN, PH_MODEL_MAX);
    float lo = up ? from : PH_MODEL_MIN;
    float hi = up ? PH_MODEL_MAX : from;
    for (int i = 0; i < 30; i++)
    {
        float mid = 0.5f * (lo + hi);
        float need = fabsf(ph_model_dose_ml(from, mid, volume_l)); // mL to get from `from` to `mid`
        // up: if reaching `mid` takes less than ml, the result is above mid. down: below mid.
        if ((need < ml) == up)
            lo = mid;
        else
            hi = mid;
    }
    return 0.5f * (lo + hi);
}

/* Run a dosing pump for `ml` mL and report it to the server. s_per_ml = seconds
 * of running per mL for that pump. runPump() takes whole SECONDS, so the dose is
 * rounded to the nearest second. The pump itself rests 10 s after every 30 s.
 * Returns the mL actually dosed (0 if the dose was too small to run). */
static float run_dose_ml_rate(dosingPump &pump, const char *name, float ml, float s_per_ml)
{
    int secs = (int)lroundf(ml * s_per_ml);
    if (secs < 1)
    {
        return 0.0f;
    }
    pump.setSpeed(DOSE_SPEED);
    pump.runPump(secs);
    float given = secs / s_per_ml;
    char extra[96];
    snprintf(extra, sizeof(extra), "\"pump\":\"%s\",\"ms\":%ld,\"ml\":%.2f",
             name, (long)secs * 1000L, given);
    hydro_mqtt_event("dose", extra);
    return given;
}

/* pH pumps: PUMP_S_PER_ML seconds per mL. */
static float run_dose_ml(dosingPump &pump, const char *name, float ml)
{
    return run_dose_ml_rate(pump, name, ml, PUMP_S_PER_ML);
}

static float read_ph_now(float temperature)
{
    ph_sensor.ADC_read();                  // read the voltage
    return ph_sensor.read_ph(temperature) + 0.15f; // convert to pH with temperature compensation
}

/* ===== Mixing, measuring, "core band" =====================================
 * Every time TDS and pH are measured the water is mixed first, then left to
 * settle with the mixer OFF, then TDS is read, then (not at the same time) pH. */
#define MIX_BEFORE_MEASURE_MS (5UL * 60UL * 1000UL) // mixer RUNNING time (5 min in all) before every measurement
#define MIXER_BURST_ON_MS (1UL * 60UL * 1000UL) // the mixer runs in bursts of 1 min...
#define MIXER_BURST_OFF_MS 10000UL    // ...with this long off between bursts (H-bridge cool-down)
#define MEASURE_SETTLE_MS 30000UL     // wait, mixer off, before reading the sensors
#define SENSOR_GAP_MS 2000UL          // gap between the TDS reading and the pH reading
#define CONDITION_MIN_IDLE_MS 5000UL  // water_condition sleeps at least this long between cycles,
                                      // so a waiting water pump can take the lock

/* Dosing aims for, and stops once the reading is inside, the MIDDLE part of the
 * app's range: the centre CONTROL_CORE_FRACTION of it (0.5 = the middle 50%).
 * Range 5.0 - 7.0 -> core 5.5 - 6.5. The final check uses the whole range. */
#define CONTROL_CORE_FRACTION 0.5f

static void control_core_band(float lo, float hi, float *core_lo, float *core_hi)
{
    float margin = 0.5f * (1.0f - CONTROL_CORE_FRACTION) * (hi - lo);
    *core_lo = lo + margin;
    *core_hi = hi - margin;
}

/* Run the mixer for total_on_ms of RUNNING time, in bursts of burst_on_ms with
 * burst_off_ms off between bursts. The last burst is shortened so the running
 * time adds up to exactly total_on_ms. No off gap after the final burst. The
 * motor lock is held only during each burst. */
static void mixer_run_for_ms(uint32_t total_on_ms, uint32_t burst_on_ms, uint32_t burst_off_ms)
{
    if (burst_on_ms == 0)
    {
        return; // would never finish
    }
    uint32_t on_done = 0;
    while (on_done < total_on_ms)
    {
        uint32_t on = total_on_ms - on_done;
        if (on > burst_on_ms)
        {
            on = burst_on_ms;
        }
        motors_lock();
        mixerMotor.start();
        vTaskDelay(pdMS_TO_TICKS(on));
        mixerMotor.stop();
        motors_unlock();
        on_done += on;
        if (on_done < total_on_ms)
        {
            vTaskDelay(pdMS_TO_TICKS(burst_off_ms)); // let the H-bridge cool
        }
    }
}

/* Mix, then wait with every motor off. Call this right before reading sensors. */
static void mix_before_measure(void)
{
    ESP_LOGI(TAG, "MIXER: %lu s before measuring", (unsigned long)(MIX_BEFORE_MEASURE_MS / 1000));
    mixer_run_for_ms(MIX_BEFORE_MEASURE_MS, MIXER_BURST_ON_MS, MIXER_BURST_OFF_MS);
    vTaskDelay(pdMS_TO_TICKS(MEASURE_SETTLE_MS));
}

/* Water temperature (needed for pH and TDS). A DS18B20 conversion takes up to
 * 750 ms (12-bit), so give it time before the first read. ret: 0 = ok,
 * 1 = conversion not finished yet (normal), 2 = sensor disconnected (real fault). */
static void read_water_temperature(float &temperature)
{
    waterTemperature_sensor.requestTemperature();
    vTaskDelay(pdMS_TO_TICKS(800));
    uint8_t ret = waterTemperature_sensor.readTemperatureC(temperature);
    while (ret != 0)
    {
        ESP_LOGI(TAG, "water temp %d", ret);
        if (ret == 2)
        {
            char extra[48];
            snprintf(extra, sizeof(extra), "\"sensor\":\"water_temp\",\"code\":%d", ret);
            hydro_mqtt_event("sensor_error", extra);
        }
        vTaskDelay(500 / portTICK_PERIOD_MS);
        ret = waterTemperature_sensor.readTemperatureC(temperature);
    }
    ESP_LOGI(TAG, "Water Temperature: %.2f °C", temperature);
    set_water_temp(temperature);
}

static float read_tds_now(float temperature)
{
    float tds = tds_sensor.readTDS(temperature);
    HLOG("Water TDS: %.2f ppm", tds);
    set_TDS(tds);
    return tds;
}

/* Mix, then measure temperature, TDS and (after a short gap, never at the same
 * time) pH. */
static void measure_tds_ph(float *tds, float *ph, float *temperature)
{
    mix_before_measure();
    read_water_temperature(*temperature);
    *tds = read_tds_now(*temperature);
    vTaskDelay(pdMS_TO_TICKS(SENSOR_GAP_MS));
    *ph = read_ph_now(*temperature);
    HLOG("Water pH: %.2f", *ph);
    set_pH(*ph);
    {
        char extra[96];
        snprintf(extra, sizeof(extra), "\"temp\":%.2f,\"tds\":%.1f,\"ph\":%.2f", *temperature, *tds, *ph);
        hydro_mqtt_event("reading", extra);
    }
    ESP_LOGI(TAG, "DATA,%lld,%.2f,%.1f,%.2f", esp_timer_get_time() / 1000000LL, *temperature, *tds, *ph);
}

/* ===== TDS CONTROL =========================================================
 * No titration data for TDS, so the dose comes from what ppm means: parts per
 * million, i.e. mg of dissolved solids per litre. For now TDS is only brought DOWN,
 * by adding distilled water, treated as 0 ppm (C1*V1 = C2*V2):
 *   V_dose = V_current * (TDS_current / TDS_target - 1)
 * V_current starts at TANK_VOLUME_L and grows by the water already added this cycle.
 * Nutrient dosing (TDS too low) is switched off with TDS_NUTRIENT_ENABLED 0: a low
 * reading only gives a warning. The nutrient model (ppm rises with mL per litre,
 * TDS_PPM_PER_ML_PER_L) is kept for when you turn it on.
 * An integral-style trim learns, after every dose, how far the real tank is from
 * this model (same idea as the pH trim). */
#define TDS_NUTRIENT_ENABLED 0      // 1 = also dose nutrient when TDS is below the middle of the range
#define TDS_DILUTE_WATER_PPM 5.0f   // distilled water measured about 5 ppm (the dilution equation treats it as 0)
#define TDS_PPM_PER_ML_PER_L 237.5f // (nutrient, only used if enabled) ppm added per (mL of nutrient per
                                    // litre of water); the collection run read 1187 ppm for 5 mL/L. TODO: check
#define TDS_NUTRIENT_S_PER_ML 5.0f  // nutrient pump: seconds of running per mL. TODO: measure
#define TDS_DILUTE_S_PER_ML 5.0f    // dilute pump: seconds of running per mL. TODO: measure
#define TDS_DOSE_FRACTION 0.8f      // each dose aims this fraction of the way to the middle of the range
#define TDS_MAX_NUTRIENT_DOSE_ML 30.0f  // never more nutrient than this in one dose
#define TDS_MAX_DILUTE_DOSE_ML 300.0f   // never more dilute water than this in one dose
#define TDS_LEARN_MIN_DELTA 20.0f   // only learn from TDS moves at least this big (ppm)
#define TDS_TRIM_RATE 0.5f
#define TDS_TRIM_MIN 0.3f
#define TDS_TRIM_MAX 3.0f

static float tds_trim_up = 1.0f;   // multiplier for nutrient doses (1.0 = model is exact)
static float tds_trim_down = 1.0f; // multiplier for dilute doses

/* Reagent (mL) to move volume_l litres from `from` to `to` ppm.
 * Positive = nutrient, negative = dilute (distilled) water, 0 = nothing to do. */
/* TDS the model expects after adding `ml` (nutrient if up, else distilled water). */
static float tds_model_expected(float from, float ml, bool up, float volume_l)
{
    if (up)
        return from + TDS_PPM_PER_ML_PER_L * ml / volume_l;
    return from * volume_l / (volume_l + ml / 1000.0f);
}

static float tds_model_dose_ml(float from, float to, float volume_l)
{
    if (to > from)
    {
        return volume_l * (to - from) / TDS_PPM_PER_ML_PER_L;
    }
    if (to < from && to > 0.0f)
    {
        // V_dose = V_current * (TDS_current / TDS_target - 1), in mL
        return -volume_l * 1000.0f * (from / to - 1.0f);
    }
    return 0.0f;
}

/* Bring `tds` into the core band of [cfg.tds_min, cfg.tds_max]. Returns the last
 * TDS reading; *dosed is set if anything was dosed. Measures again (after mixing)
 * after every dose. */
static float tds_control(float tds, float temperature, const hydro_config_t &cfg, bool *dosed)
{
    *dosed = false;
    if (!(cfg.tds_min < cfg.tds_max))
    {
        ESP_LOGW(TAG, "TDS: invalid range [%ld, %ld], not dosing", (long)cfg.tds_min, (long)cfg.tds_max);
        hydro_mqtt_event("warning", "\"msg\":\"invalid TDS range, TDS control skipped\"");
        return tds;
    }
    float core_lo, core_hi;
    control_core_band((float)cfg.tds_min, (float)cfg.tds_max, &core_lo, &core_hi);
    const float optimal = 0.5f * (core_lo + core_hi);
    int last_dir = 0; // +1 = last dose was nutrient, -1 = dilute, 0 = none yet
    float volume_l = TANK_VOLUME_L; // V_current: grows with every dose this cycle

    for (int i = 0; i < MAX_DOSAGE; i++)
    {
        if (!std::isfinite(tds) || tds < 0.0f)
        {
            ESP_LOGW(TAG, "TDS: no valid reading, not dosing");
            hydro_mqtt_event("sensor_error", "\"sensor\":\"tds\"");
            break;
        }
        if (tds >= core_lo && tds <= core_hi)
        {
            ESP_LOGI(TAG, "TDS: %.1f in the middle of the range [%.1f, %.1f]", tds, core_lo, core_hi);
            break;
        }

#if !TDS_NUTRIENT_ENABLED
        if (tds < core_lo)
        {
            HLOG("TDS: %.1f is below the middle of the range [%.1f, %.1f]; nutrient dosing is off, not dosing", tds, core_lo, core_hi);
            hydro_mqtt_event("warning", "\"msg\":\"TDS low, nutrient dosing is off\"");
            break;
        }
#endif
        float aim = tds + TDS_DOSE_FRACTION * (optimal - tds);
        float dose = tds_model_dose_ml(tds, aim, volume_l);
        bool up = dose > 0.0f;
        float trim_used = up ? tds_trim_up : tds_trim_down;
        float ml = fabsf(dose) * trim_used;
        float cap = up ? TDS_MAX_NUTRIENT_DOSE_ML : TDS_MAX_DILUTE_DOSE_ML;
        if (ml > cap)
        {
            ml = cap;
        }
        {
            // Server log: the calculation behind this dose.
            char extra[160];
            snprintf(extra, sizeof(extra),
                     "\"pump\":\"%s\",\"tds\":%.1f,\"target\":%.1f,\"mid\":%.1f,\"vol_l\":%.3f,"
                     "\"model_ml\":%.2f,\"trim\":%.2f,\"ml\":%.2f",
                     up ? "nutrient" : "dilute", tds, aim, optimal, volume_l, fabsf(dose), trim_used, ml);
            hydro_mqtt_event("tds_calc", extra);
        }

        // Never swing nutrient -> dilute -> nutrient in one go.
        int dir = up ? 1 : -1;
        if (last_dir != 0 && dir != last_dir)
        {
            ESP_LOGW(TAG, "TDS: %.1f overshot, not reversing direction this cycle", tds);
            hydro_mqtt_event("warning", "\"msg\":\"TDS overshoot, not reversing dose\"");
            break;
        }
        last_dir = dir;

        ESP_LOGI(TAG, "TDS: %.1f -> aim %.1f (middle %.1f): %s %.2f mL (trim %.2f)",
                 tds, aim, optimal, up ? "NUTRIENT" : "DILUTE", ml, up ? tds_trim_up : tds_trim_down);
        motors_lock();
        float given = run_dose_ml_rate(up ? nutrientPump : dilutePump, up ? "nutrient" : "dilute", ml,
                                       up ? TDS_NUTRIENT_S_PER_ML : TDS_DILUTE_S_PER_ML);
        motors_unlock();
        if (given <= 0.0f)
        {
            ESP_LOGW(TAG, "TDS: dose too small to run (%.2f mL), stopping", ml);
            break;
        }
        *dosed = true;
        float vol_before = volume_l;
        if (!up)
            volume_l += given / 1000.0f; // distilled water adds to the tank

        // measure again: mix first
        float before = tds;
        mix_before_measure();
        tds = read_tds_now(temperature);

        // Learn: which dose would the model say explains the TDS move we saw?
        bool right_way = std::isfinite(tds) && (up ? (tds > before) : (tds < before));
        if (right_way && fabsf(tds - before) >= TDS_LEARN_MIN_DELTA)
        {
            float model_ml = fabsf(tds_model_dose_ml(before, tds, vol_before));
            if (model_ml > 0.0f)
            {
                float &trim = up ? tds_trim_up : tds_trim_down;
                trim += TDS_TRIM_RATE * (given / model_ml - trim);
                trim = ph_clampf(trim, TDS_TRIM_MIN, TDS_TRIM_MAX);
                ESP_LOGI(TAG, "TDS: %s trim now %.2f", up ? "nutrient" : "dilute", trim);
            }
        }
        {
            // Server log: what the dose did vs. what the equation expected.
            char extra[160];
            snprintf(extra, sizeof(extra),
                     "\"pump\":\"%s\",\"before\":%.1f,\"after\":%.1f,\"expect\":%.1f,\"ml\":%.2f,"
                     "\"vol_l\":%.3f,\"trim\":%.2f",
                     up ? "nutrient" : "dilute", before, tds, tds_model_expected(before, given, up, vol_before),
                     given, volume_l, up ? tds_trim_up : tds_trim_down);
            hydro_mqtt_event("tds_result", extra);
        }
    }
    return tds;
}
/* ===== end TDS CONTROL ==================================================== */

/* Bring `ph` into the core band (middle CONTROL_CORE_FRACTION) of
 * [cfg.ph_min, cfg.ph_max]. Returns the last pH reading. */
static float ph_control(float ph, float temperature, const hydro_config_t &cfg)
{
    if (!(cfg.ph_min < cfg.ph_max))
    {
        ESP_LOGW(TAG, "PH: invalid band [%.2f, %.2f], not dosing", cfg.ph_min, cfg.ph_max);
        hydro_mqtt_event("warning", "\"msg\":\"invalid pH band, pH control skipped\"");
        return ph;
    }
    float core_lo, core_hi;
    control_core_band(cfg.ph_min, cfg.ph_max, &core_lo, &core_hi);
    const float optimal = 0.5f * (core_lo + core_hi);
    int last_dir = 0; // +1 = last dose was pH up, -1 = pH down, 0 = none yet

    for (int i = 0; i < MAX_DOSAGE; i++)
    {
        if (!std::isfinite(ph) || ph < PH_SENSOR_MIN_VALID || ph > PH_SENSOR_MAX_VALID)
        {
            ESP_LOGW(TAG, "PH: reading %.2f looks like a sensor fault, not dosing", ph);
            hydro_mqtt_event("sensor_error", "\"sensor\":\"ph\"");
            break;
        }
        if (ph >= core_lo && ph <= core_hi)
        {
            ESP_LOGI(TAG, "PH: %.2f in the middle of the range [%.2f, %.2f]", ph, core_lo, core_hi);
            break; // anywhere inside the core band is fine, it does not have to equal optimal
        }

        // Aim towards optimal (not past it), and never more than PH_MAX_STEP at once.
        float aim = ph + PH_DOSE_FRACTION * (optimal - ph);
        aim = ph_clampf(aim, ph - PH_MAX_STEP, ph + PH_MAX_STEP);

        float dose = ph_model_dose_ml(ph, aim, PH_RESERVOIR_L);
        bool up = dose > 0.0f;
        float trim_used = up ? ph_trim_up : ph_trim_down;
        float ml = fabsf(dose) * trim_used;

        // Never swing up -> down -> up in one go: if the last dose overshot the band,
        // stop and let the next cycle sort it out.
        int dir = up ? 1 : -1;
        if (last_dir != 0 && dir != last_dir)
        {
            ESP_LOGW(TAG, "PH: %.2f overshot, not reversing direction this cycle", ph);
            hydro_mqtt_event("warning", "\"msg\":\"pH overshoot, not reversing dose\"");
            break;
        }
        last_dir = dir;

        // Safety budget: never dose more than PH_MAX_TOTAL_DOSE_ML (up + down) per window.
        float left = ph_dose_budget_left();
        if (left < 1.0f / PUMP_S_PER_ML)
        {
            ESP_LOGW(TAG, "PH: dose limit reached (%.1f of %.1f mL), not dosing", ph_dosed_ml, PH_MAX_TOTAL_DOSE_ML);
            char lim[96];
            snprintf(lim, sizeof(lim), "\"msg\":\"pH dose limit reached\",\"dosed_ml\":%.1f,\"limit_ml\":%.1f",
                     ph_dosed_ml, PH_MAX_TOTAL_DOSE_ML);
            hydro_mqtt_event("warning", lim);
            break;
        }
        if (ml > left)
        {
            ml = floorf(left * PUMP_S_PER_ML) / PUMP_S_PER_ML; // use up what is left, no more
        }
        ESP_LOGI(TAG, "PH: %.2f -> aim %.2f (optimal %.2f): %s %.2f mL (trim %.2f)",
                 ph, aim, optimal, up ? "UP" : "DOWN", ml, up ? ph_trim_up : ph_trim_down);
        {
            // Server log: the calculation behind this dose.
            char extra[160];
            snprintf(extra, sizeof(extra),
                     "\"pump\":\"%s\",\"ph\":%.2f,\"target\":%.2f,\"mid\":%.2f,\"vol_l\":%.3f,"
                     "\"model_ml\":%.2f,\"trim\":%.2f,\"ml\":%.2f",
                     up ? "ph_up" : "ph_down", ph, aim, optimal, (float)PH_RESERVOIR_L, fabsf(dose), trim_used, ml);
            hydro_mqtt_event("ph_calc", extra);
        }

        motors_lock();
        float given = run_dose_ml(up ? pHupPump : pHdownPump, up ? "ph_up" : "ph_down", ml);
        motors_unlock();
        if (given <= 0.0f)
        {
            ESP_LOGW(TAG, "PH: dose too small to run (%.2f mL), stopping", ml);
            break;
        }
        ph_dosed_ml += given;
        HLOG("PH: dosed %.1f of %.1f mL allowed this window", ph_dosed_ml, PH_MAX_TOTAL_DOSE_ML);

        // measure again after dosing: mix first, then settle with the mixer off
        ESP_LOGI(TAG, "PH Measure again -- %d", i);
        mix_before_measure();
        float before = ph;
        ph = read_ph_now(temperature);
        ESP_LOGI(TAG, "Water pH: %.2f", ph);
        set_pH(ph);

        // Learn: which dose would the model say explains the pH move we saw?
        bool right_way = up ? (ph > before) : (ph < before);
        if (right_way && fabsf(ph - before) >= PH_LEARN_MIN_DELTA)
        {
            float model_ml = fabsf(ph_model_dose_ml(before, ph, PH_RESERVOIR_L));
            if (model_ml > 0.0f)
            {
                float measured = given / model_ml; // true dose / model dose
                float &trim = up ? ph_trim_up : ph_trim_down;
                trim += PH_TRIM_RATE * (measured - trim);
                trim = ph_clampf(trim, PH_TRIM_MIN, PH_TRIM_MAX);
                ESP_LOGI(TAG, "PH: %s trim now %.2f", up ? "up" : "down", trim);
            }
        }
        {
            // Server log: what the dose did vs. where it was aimed.
            char extra[160];
            snprintf(extra, sizeof(extra),
                     "\"pump\":\"%s\",\"before\":%.2f,\"after\":%.2f,\"target\":%.2f,\"expect\":%.2f,"
                     "\"ml\":%.2f,\"window_ml\":%.1f,\"trim\":%.2f",
                     up ? "ph_up" : "ph_down", before, ph, aim,
                     ph_model_expected(before, given, up, PH_RESERVOIR_L), given, ph_dosed_ml,
                     up ? ph_trim_up : ph_trim_down);
            hydro_mqtt_event("ph_result", extra);
        }
    }
    return ph;
}
/* ===== pH CONTROL END ===================================================== */

/* Dosing control must not start until the board has joined Wi-Fi (the user has
 * done the setup from the app). True once the Wi-Fi station has an IP address. */
#define WAIT_FOR_APP_CONFIG 0 // 1 = also wait until the app has sent pH/TDS settings (version > 0)

static bool wifi_has_ip(void)
{
    esp_netif_t *sta = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
    if (sta == NULL)
        return false;
    esp_netif_ip_info_t ip;
    return esp_netif_get_ip_info(sta, &ip) == ESP_OK && ip.ip.addr != 0;
}

static void wait_for_wifi(void)
{
#if !USE_WIFI
    ESP_LOGW(TAG, "USE_WIFI is 0: no Wi-Fi, dosing control starting now");
    return;
#endif
    ESP_LOGI(TAG, "Dosing control waiting for Wi-Fi...");
    while (!wifi_has_ip())
    {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
    ESP_LOGI(TAG, "Wi-Fi connected");
#if WAIT_FOR_APP_CONFIG
    hydro_config_t c;
    hydro_config_get(&c);
    while (c.version == 0)
    {
        vTaskDelay(pdMS_TO_TICKS(1000));
        hydro_config_get(&c);
    }
    ESP_LOGI(TAG, "Settings received from the app");
#endif
    ESP_LOGI(TAG, "Dosing control starting");
}

extern "C" void app_main(void)
{
    initArduino();

#if DOSING_ML
    dilutePump.begin();
    ESP_LOGI(TAG, "Dilute Pump start running");
    dilutePump.runPump(100); // was intially 5
    ESP_LOGI(TAG, "Dilute Pump end");
    vTaskDelay(100000000);
#endif

#if DOSING_TEST_ONLY
    {
        nutrientPump.begin();
        dilutePump.begin();
        pHupPump.begin();
        pHdownPump.begin();

        struct
        {
            dosingPump *p;
            int gpio;
            const char *name;
        } pumps[] = {
            {&nutrientPump, NUTRIENT_PIN, "nutrient"},
            {&dilutePump, DILUTE_PIN, "dilute"},
            {&pHupPump, PHUP_PIN, "ph_up"},
            {&pHdownPump, PHDOWN_PIN, "ph_down"},
        };
        ESP_LOGW(TAG, "=== DOSING TEST ONLY: everything else is disabled ===");
        while (true)
        {
            ESP_LOGW(TAG, "=== all pumps OFF (3 s) ===");
            vTaskDelay(pdMS_TO_TICKS(3000));
            for (auto &t : pumps)
            {
                ESP_LOGW(TAG, "=== only GPIO %d (%s) should run now ===", t.gpio, t.name);
                t.p->setSpeed(100);
                t.p->runPump(5);

                ESP_LOGW(TAG, "=== all pumps OFF (3 s) ===");
                vTaskDelay(pdMS_TO_TICKS(3000));
            }
        }
    }
#endif

    Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);

    // Both probes go through the ADS1115. If it doesn't answer, every reading is 0 V
    // (TDS 0 ppm, pH ~0.3), so say so instead of failing silently.
    if (ph_sensor.ADC_init() != 0)
        HLOG("ADS1115 (pH) not found at I2C 0x48 on SDA %d / SCL %d: check its power, GND and I2C wires",
             I2C_SDA_PIN, I2C_SCL_PIN);
    ph_sensor.ph_init();
    ph_sensor.begin();

    if (tds_sensor.init() != 0)
        HLOG("ADS1115 (TDS) not found at I2C 0x48: TDS will read 0");
#if PH_USE_ESP32_ADC && TDS_USE_ESP32_ADC
    // ADS1115 bypassed: both probes are read by the ESP32's own ADC.
    HLOG("pH on ESP32 ADC GPIO %d: %.0f mV, TDS on ESP32 ADC GPIO %d: %.3f V",
         PH_ESP32_ADC_GPIO, ph_sensor.ADC_read(), TDS_ESP32_ADC_GPIO, tds_sensor.readVoltage());
#else
    else
    {
        // Raw voltage on every ADS1115 input (A0 = TDS, A1 = pH). With the probes
        // in water A0/A1 should be well above 0 V; 0 V means no signal reaches it.
        ads1115_diagnose();
    }
#endif

#if SENSOR_READ_ONLY
    ESP_LOGW(TAG, "=== SENSOR READ ONLY: pH and TDS every %d ms ===", SENSOR_READ_PERIOD_MS);
    while (true)
    {
        float tds_v = tds_sensor.readVoltage();
        float tds = tds_sensor.readTDS(SENSOR_READ_TEMP_C);

        vTaskDelay(pdMS_TO_TICKS(SENSOR_GAP_MS)); // TDS excitation off before reading pH

        float ph_mv = ph_sensor.ADC_read();
        float ph = ph_sensor.read_ph(SENSOR_READ_TEMP_C) + 0.15f; // same offset as read_ph_now()

        ESP_LOGI(TAG, "pH %.2f (%.0f mV) | TDS %.1f ppm (%.3f V)", ph, ph_mv, tds, tds_v);

        // Keep the pH calibration console responsive until the next reading.
        for (int i = 0; i < SENSOR_READ_PERIOD_MS / 100; i++)
        {
            ph_sensor.poll_calibration(SENSOR_READ_TEMP_C);
            vTaskDelay(pdMS_TO_TICKS(100));
        }
    }
#endif

    waterLevel_sensor.begin(9600);

    waterTemperature_sensor.begin();

    growLight1.light_init();
    growLight2.light_init();

    mixerMotor.begin();

    nutrientPump.begin();
    pHupPump.begin();
    pHdownPump.begin();
    dilutePump.begin();
    waterPump.begin();

    float voltage = 0;
    float phValue = 7.0;
    float temperature = 25;

    ESP_ERROR_CHECK(nvs_flash_init());

    hydro_config_init(); // load saved settings (or defaults) from flash

#if USE_WIFI
    initialise_wifi(); // starts the TCP server and the cloud (MQTT) connection once it has an IP
#else
    ESP_LOGW(TAG, "USE_WIFI is 0: Wi-Fi and MQTT are off");
#endif
    // socket_task_ready = xSemaphoreCreateBinary();

    // xTaskCreate(&sensor_data_update_task, "sensor_data_update_task", 128, NULL, 2, NULL);
    // xTaskCreate(&wifi_enterprise_task, "wifi_enterprise_task", 4096, NULL, 5, &wifi_taskH);

    /* Initializing sequence */
    // run all dosing pumps
    // ESP_LOGI(TAG, "Initializing sequence ===========");
    // ESP_LOGI(TAG, "Init pH dosing pump - up");
    // pHupPump.setSpeed(DOSE_SPEED);
    // pHupPump.runPump(INIT_DOSING_PUMP_TIME);
    // vTaskDelay(pdMS_TO_TICKS(WAIT_TIME));

    // ESP_LOGI(TAG, "Init pH dosing pump - down");
    // pHdownPump.setSpeed(DOSE_SPEED);
    // pHdownPump.runPump(INIT_DOSING_PUMP_TIME);
    // vTaskDelay(pdMS_TO_TICKS(WAIT_TIME));

    // ESP_LOGI(TAG, "Init TDS dosing pump - nutrient");
    // nutrientPump.setSpeed(DOSE_SPEED);
    // nutrientPump.runPump(INIT_DOSING_PUMP_TIME);
    // vTaskDelay(pdMS_TO_TICKS(WAIT_TIME));

    // ESP_LOGI(TAG, "Init TDS dosing pump - dilute");
    // dilutePump.setSpeed(DOSE_SPEED);
    // dilutePump.runPump(INIT_DOSING_PUMP_TIME);
    // vTaskDelay(pdMS_TO_TICKS(WAIT_TIME));
    // ESP_LOGI(TAG, "Initializing sequence end");
    // ===============================================

#if INIT_DILUTE_PUMP_TIME > 0
    // Prime the dilute pump: fill its tube so the first real dose is the right amount.
    ESP_LOGI(TAG, "Init dilute dosing pump: %d s", INIT_DILUTE_PUMP_TIME);
    dilutePump.setSpeed(DOSE_SPEED);
    dilutePump.runPump(INIT_DILUTE_PUMP_TIME);
    ESP_LOGI(TAG, "Init dilute dosing pump done");
#endif

    controling_water = xSemaphoreCreateMutex(); // starts unlocked
    camera_shot_done = xSemaphoreCreateBinary();
    water_level_lock = xSemaphoreCreateMutex();
    water_condition_lock = xSemaphoreCreateMutex();
    if (controling_water == NULL || camera_shot_done == NULL || water_level_lock == NULL || water_condition_lock == NULL)
    {
        ESP_LOGE("APP_MAIN", "Failed to create motor lock");
        abort();
    }

#if TDS_MIX_TEST
#if USE_WIFI
    // Readings are only sent while connected, so wait (up to 2 min) for the server first.
    for (int i = 0; i < 120 && !hydro_mqtt_connected(); i++)
        vTaskDelay(pdMS_TO_TICKS(1000));
    ESP_LOGW(TAG, "MQTT %s", hydro_mqtt_connected() ? "connected: readings go over Wi-Fi too"
                                                    : "NOT connected: readings only on USB until it connects");
#endif
    ESP_LOGW(TAG, "=== TDS MIX TEST: mix %lu s -> temp + TDS -> wait %lu s, repeating ===",
             (unsigned long)(TDS_TEST_MIX_MS / 1000), (unsigned long)(TDS_TEST_WAIT_MS / 1000));
    while (true)
    {
        ESP_LOGI(TAG, "MIXER: %lu s", (unsigned long)(TDS_TEST_MIX_MS / 1000));
        mixer_run_for_ms(TDS_TEST_MIX_MS, MIXER_BURST_ON_MS, MIXER_BURST_OFF_MS);

        // Water temperature; after 3 failed tries use 25 C so the test never hangs.
        float temperature = 25.0f;
        waterTemperature_sensor.requestTemperature();
        vTaskDelay(pdMS_TO_TICKS(800));
        float t;
        bool ok = false;
        for (int i = 0; i < 3 && !ok; i++)
        {
            ok = waterTemperature_sensor.readTemperatureC(t) == 0;
            if (!ok)
                vTaskDelay(pdMS_TO_TICKS(500));
        }
        if (ok)
            temperature = t;
        else
            ESP_LOGW(TAG, "water temp not read, using 25.0 C");

        float tds = tds_sensor.readTDS(temperature);
        long long board_s = esp_timer_get_time() / 1000000LL;
        ESP_LOGI(TAG, "TDSDATA,%lld,%.2f,%.1f", board_s, temperature, tds);
        char extra[96];
        snprintf(extra, sizeof(extra), "\"board_s\":%lld,\"temp\":%.2f,\"tds\":%.1f", board_s, temperature, tds);
        hydro_mqtt_event("tds_test", extra); // dropped if not connected right now
        if (!hydro_mqtt_connected())
            ESP_LOGW(TAG, "MQTT not connected: this reading was not sent over Wi-Fi");

        ESP_LOGI(TAG, "waiting %lu s", (unsigned long)(TDS_TEST_WAIT_MS / 1000));
        vTaskDelay(pdMS_TO_TICKS(TDS_TEST_WAIT_MS));
    }
#endif

    xTaskCreate(water_pump_task, "water_pump", 4096, NULL, WATER_PUMP_TASK_PRIO, NULL);
    xTaskCreate(water_condition_task, "water_condition", 8192, NULL, WATER_CONDITION_TASK_PRIO, NULL);
    xTaskCreate(ph_cal_task, "ph_cal", 4096, NULL, 1, NULL);
    // Camera before the grow lights, so the lights can wake it on the first switch.
    xTaskCreate(camera_task, "camera", 4096, NULL, CAMERA_TASK_PRIO, &camera_task_handle);
    xTaskCreate(growlight_task, "growlight", 4096, NULL, GROWLIGHT_TASK_PRIO, NULL);
    // The wireless task (priority 2) is started by hydro_mqtt_start() once Wi-Fi is up.
}

/* ===== ADS1115 boot check (TEMPORARY, for the pH/TDS = 0 problem) ==========
 * Talks to the chip directly over I2C and logs what it actually returns. */
static int ads_reg_read(uint8_t reg, uint16_t *val)
{
    Wire.beginTransmission(0x48);
    Wire.write(reg);
    int err = Wire.endTransmission(false);
    if (err) return err;                       // 2 = no ACK on address, 3 = no ACK on data
    if (Wire.requestFrom((uint8_t)0x48, (uint8_t)2) != 2) return 10;
    *val = (uint16_t)(Wire.read() << 8);
    *val |= (uint16_t)Wire.read();
    return 0;
}

static void ads1115_diagnose(void)
{
    // Who is on the I2C bus at all?
    char found[96] = "";
    for (uint8_t a = 0x08; a < 0x78; a++) {
        Wire.beginTransmission(a);
        if (Wire.endTransmission() == 0) {
            size_t n = strlen(found);
            snprintf(found + n, sizeof(found) - n, " 0x%02X", a);
        }
    }
    HLOG("I2C devices found:%s", found[0] ? found : " NONE");

    // Config register: a healthy, just-reset ADS1115 reads 0x8583 (or what the
    // driver last wrote). 0x0000 / 0xFFFF means it isn't really answering.
    uint16_t cfg = 0;
    int e = ads_reg_read(0x01, &cfg);
    HLOG("ADS1115 config register: %s0x%04X (err %d)", e ? "READ FAILED " : "", cfg, e);

    for (int ch = 0; ch < 4; ch++) {
        // Single-shot, AINch vs GND, +/-4.096 V, 128 SPS, comparator off.
        uint16_t c = 0x8000 | ((uint16_t)(4 + ch) << 12) | (1 << 9) | (1 << 8) | (4 << 5) | 3;
        Wire.beginTransmission(0x48);
        Wire.write(0x01);
        Wire.write(c >> 8);
        Wire.write(c & 0xFF);
        int we = Wire.endTransmission();
        delay(15);
        uint16_t after = 0, raw = 0;
        int ce = ads_reg_read(0x01, &after);
        int re = ads_reg_read(0x00, &raw);
        HLOG("ADS1115 A%d: raw %d = %.4f V (write err %d, config now 0x%04X err %d, read err %d)",
             ch, (int16_t)raw, (int16_t)raw * 4.096f / 32768.0f, we, after, ce, re);
    }
}

/* ===== water level (shared by water_condition and water_pump) ============ */
#define WATER_LEVEL_TRIES 5 // 1 s apart
// Below this much water (cm, reservoir is 30 cm deep) the tank pauses all
// dosing and pumping and alerts the phones, until someone adds water and
// confirms in the app. TODO: tune for the real reservoir. 0 = never pause.
#define WATER_LOW_LOCKOUT_CM 5.0f

static volatile bool water_low_paused = false;

/* The server says someone confirmed in the app that they added water
 * (called from hydro_mqtt.c). */
extern "C" void hydro_water_refilled(void)
{
    if (water_low_paused)
    {
        water_low_paused = false;
        HLOG("Water added (confirmed in the app): resuming");
        hydro_mqtt_event("water_refilled", NULL);
    }
}

/* Called with water_condition_lock held. If the water is too low, pauses: lets
 * go of the lock, waits for the refill confirmation, and returns true so the
 * caller starts its loop again (which re-checks the level). */
static bool pause_if_water_low(float level_cm, TickType_t *last_wake)
{
    if (level_cm >= 0 && level_cm < WATER_LOW_LOCKOUT_CM)
        water_low_paused = true;
    if (!water_low_paused)
        return false;

    xSemaphoreGive(water_condition_lock);
    HLOG("Water level %.1f cm is too low: paused until water is added and confirmed in the app", level_cm);
    char extra[32];
    snprintf(extra, sizeof(extra), "\"water_level\":%.1f", level_cm);
    for (int i = 0; water_low_paused; i++)
    {
        // Tell the server now and every 10 min, in case we were offline
        // (it only alerts the phones once per pause).
        if (i % 120 == 0)
            hydro_mqtt_event("water_low", extra);
        vTaskDelay(pdMS_TO_TICKS(5000));
    }
    *last_wake = xTaskGetTickCount(); // don't try to catch up on missed cycles
    return true;
}

/* Read the ultrasonic level sensor, retrying for a few seconds. Returns cm of
 * water, or -1 if there's no valid reading (an alert is sent once per call). */
static float read_water_level(void)
{
    xSemaphoreTake(water_level_lock, portMAX_DELAY);
    float d = -1.0f;
    for (int i = 0; i < WATER_LEVEL_TRIES; i++)
    {
        waterLevel_sensor.update();
        d = waterLevel_sensor.getWaterLevel();
        if (d >= 0)
            break;
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
    xSemaphoreGive(water_level_lock);

    if (d < 0)
    {
        ESP_LOGW(TAG, "Water level: no valid reading");
        hydro_mqtt_event("sensor_error", "\"sensor\":\"water_level\"");
        return -1.0f;
    }
    set_water_level(d);
    return d;
}

/* ===== Water condition control (priority 6, the highest) =================
 * One cycle, in this order:
 *   1. mix with the mixer motor (mixer off again before any reading)
 *   2. measure TDS, then pH (one after the other)
 *   3. dose for TDS, aiming for the middle CONTROL_CORE_FRACTION of the range
 *   4. dose for pH, same
 *   5. mix and measure TDS and pH again, and check them against the FULL range
 * The whole cycle holds water_condition_lock, so the water pump task cannot run
 * during it. The motor lock is only held while a dosing pump or the mixer runs. */
/* One reading right at boot (mix, settle, then measure), so the CSV gets a row
 * as soon as the first mix is done. Never waits on a missing temperature
 * sensor: after 3 tries it uses 25 C. */
static void log_data_at_boot(float &temperature)
{
    xSemaphoreTake(water_condition_lock, portMAX_DELAY); // water pump waits while we mix and measure
    mix_before_measure();
    waterTemperature_sensor.requestTemperature();
    vTaskDelay(pdMS_TO_TICKS(800));
    float t;
    bool ok = false;
    for (int i = 0; i < 3 && !ok; i++)
    {
        ok = waterTemperature_sensor.readTemperatureC(t) == 0;
        if (!ok)
            vTaskDelay(pdMS_TO_TICKS(500));
    }
    if (ok)
        temperature = t;
    else
        ESP_LOGW(TAG, "water temp not read at boot, using %.1f C", temperature);

    float tds = read_tds_now(temperature);
    vTaskDelay(pdMS_TO_TICKS(SENSOR_GAP_MS));
    float ph = read_ph_now(temperature);
    HLOG("Water pH: %.2f", ph);
    set_pH(ph);
    ESP_LOGI(TAG, "DATA,%lld,%.2f,%.1f,%.2f", esp_timer_get_time() / 1000000LL, temperature, tds, ph);
    xSemaphoreGive(water_condition_lock);
}

static void water_condition_task(void *arg)
{
    TickType_t xLastWakeTime = xTaskGetTickCount();
    float temperature = 25;

    wait_for_wifi(); // no pH/TDS dosing until the board is on Wi-Fi
    log_data_at_boot(temperature); // first CSV row right away
    xLastWakeTime = xTaskGetTickCount();

    while (true)
    {
        // The water pump task waits here while we work (and we wait for it if it is running).
        xSemaphoreTake(water_condition_lock, portMAX_DELAY);

        hydro_config_t cfg;
        hydro_config_get(&cfg); // pH/TDS ranges for this cycle (may be updated from the app)

        /* Water level: just measured and reported (an alert is sent if it fails) */
        float d = read_water_level();
        if (d >= 0)
        {
            HLOG("Water level: %.1f cm", d);
        }
        if (pause_if_water_low(d, &xLastWakeTime))
            continue; // water added: start a fresh cycle (re-measures the level)

        // ==================================================
        // 1 + 2. mix, then measure TDS, then pH
        float tds = -1.0f;
        float ph = 0.0f;
        measure_tds_ph(&tds, &ph, &temperature);

        // ==================================================
        // 3. dose for TDS (middle of the range)
        bool tds_dosed = false;
        tds = tds_control(tds, temperature, cfg, &tds_dosed);

        // ==================================================
        // 4. dose for pH (middle of the range). Nutrient / dilute water change the
        // pH, so after a TDS dose read pH again (the water was just mixed for the TDS reading).
        if (tds_dosed)
        {
            vTaskDelay(pdMS_TO_TICKS(SENSOR_GAP_MS));
            ph = read_ph_now(temperature);
            HLOG("Water pH: %.2f", ph);
            set_pH(ph);
        }
        // pH calibration by typed command (ENTERPH / CALPH / EXITPH) is handled by ph_cal_task
        ph = ph_control(ph, temperature, cfg);

        // ==================================================
        // 5. mix, measure TDS and pH again, check against the full range
        measure_tds_ph(&tds, &ph, &temperature);
        bool tds_ok = std::isfinite(tds) && tds >= (float)cfg.tds_min && tds <= (float)cfg.tds_max;
        bool ph_ok = std::isfinite(ph) && ph >= cfg.ph_min && ph <= cfg.ph_max;
        if (tds_ok && ph_ok)
        {
            HLOG("Final check OK: TDS %.1f in [%ld, %ld], pH %.2f in [%.2f, %.2f]",
                 tds, (long)cfg.tds_min, (long)cfg.tds_max, ph, cfg.ph_min, cfg.ph_max);
        }
        if (!tds_ok)
        {
            char extra[96];
            snprintf(extra, sizeof(extra), "\"msg\":\"TDS still out of range after dosing\",\"tds\":%.1f", tds);
            hydro_mqtt_event("warning", extra);
            ESP_LOGW(TAG, "Final check: TDS %.1f outside [%ld, %ld]", tds, (long)cfg.tds_min, (long)cfg.tds_max);
        }
        if (!ph_ok)
        {
            char extra[96];
            snprintf(extra, sizeof(extra), "\"msg\":\"pH still out of range after dosing\",\"ph\":%.2f", ph);
            hydro_mqtt_event("warning", extra);
            ESP_LOGW(TAG, "Final check: pH %.2f outside [%.2f, %.2f]", ph, cfg.ph_min, cfg.ph_max);
        }

        xSemaphoreGive(water_condition_lock); // the water pump may run again

        // sleep until the next check, and always leave a gap so a waiting pump can take the lock
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(WATER_CON_PERIOD));
        vTaskDelay(pdMS_TO_TICKS(CONDITION_MIN_IDLE_MS));
    }
}

/* ===== Grow light control (priority 3) ====================================
 * Runs the light schedule and asks camera_task for a picture right after the
 * lights turn on and right before they turn off. */
#define LIGHT_OFF_PICTURE_WAIT_MS (5 * 60 * 1000) // max extra time lights stay on for the "off" picture

static void request_picture(void)
{
    if (camera_task_handle != NULL)
    {
        xTaskNotifyGive(camera_task_handle);
    }
}

static void growlight_task(void *arg)
{
    // One anchor for the whole schedule, so the on/off times don't drift.
    TickType_t xLastWakeTime = xTaskGetTickCount();

    while (true)
    {
        // turn on
        growLight1.light_on();
        growLight2.light_on();
        HLOG("Light ON");
        hydro_mqtt_event("light", "\"on\":true");
        request_picture(); // picture with the lights on (doesn't wait for it)
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(GROW_LIGHT_ON_TIME));

        // last picture of the day, taken before the lights go off. Waits for the
        // camera (it may itself be waiting for a pump to stop), but never longer
        // than LIGHT_OFF_PICTURE_WAIT_MS, so the schedule can't get stuck.
        xSemaphoreTake(camera_shot_done, 0); // clear an old "done"
        request_picture();
        if (xSemaphoreTake(camera_shot_done, pdMS_TO_TICKS(LIGHT_OFF_PICTURE_WAIT_MS)) != pdTRUE)
        {
            ESP_LOGW(TAG, "Camera didn't finish before lights off, turning off anyway");
        }

        // turn off
        growLight1.light_off();
        growLight2.light_off();
        HLOG("Light OFF");
        hydro_mqtt_event("light", "\"on\":false");
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(GROW_LIGHT_OFF_TIME));
    }
}

/* ===== Water pump control (priority 5) ====================================
 * Toggles the water pump, after checking the water level. There is no flow
 * sensor on the PCB, so flow isn't read. */
static void water_pump_task(void *arg)
{
    TickType_t xLastWakeTime = xTaskGetTickCount();

    while (true)
    {
        // Wait while the water condition task is mixing / measuring / dosing.
        xSemaphoreTake(water_condition_lock, portMAX_DELAY);

        float level = read_water_level();
        if (pause_if_water_low(level, &xLastWakeTime))
            continue; // water added: check the level again before pumping

        {
            // If the level reading failed, still water the plants (an alert was sent).
            motors_lock();
            waterPump.turnOn();
            HLOG("Pump ON");
            hydro_mqtt_event("pump", "\"on\":true");
            vTaskDelay(pdMS_TO_TICKS(WATER_PUMP_ON));

            waterPump.turnOff();
            HLOG("Pump OFF");
            hydro_mqtt_event("pump", "\"on\":false");
            // Release only once the pump is really off, so the camera (or dosing)
            // can't start while it's still running.
            motors_unlock();
        }
        xSemaphoreGive(water_condition_lock);

        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(WATER_PUMP_PERIOD));
    }
}

/* ===== Camera (priority 3) ================================================
 * Asks the camera board for a picture when growlight_task asks for one (lights
 * on / about to go off), and also every CONFIG_HYDRO_CAMERA_PERIOD_S if that's
 * not 0. Holds the motor lock while the camera works, so no pump, dosing pump
 * or mixer runs at the same time. */
#define CAMERA_LOCK_WAIT_MS (10 * 60 * 1000) // give up on a picture if motors stay busy this long

static void camera_task(void *arg)
{
#if CAMERA_TEST_IGNORE_MOTORS
    const TickType_t extra_period = pdMS_TO_TICKS(30 * 1000);
    ESP_LOGW(TAG, "CAMERA_TEST_IGNORE_MOTORS is on: pictures every 30 s even while motors run");
#elif CONFIG_HYDRO_CAMERA_PERIOD_S > 0
    const TickType_t extra_period = pdMS_TO_TICKS(CONFIG_HYDRO_CAMERA_PERIOD_S * 1000);
#else
    const TickType_t extra_period = portMAX_DELAY; // only when the lights ask
#endif

    // Give Wi-Fi, the server connection and the camera board up to a minute
    // to come up, so the first "lights on" picture isn't skipped at boot.
    for (int i = 0; i < 60 && !hydro_mqtt_camera_online(); i++)
    {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }

    while (true)
    {
        // Wait for the grow lights to ask, or for the periodic picture.
        ulTaskNotifyTake(pdTRUE, extra_period);

        if (!hydro_mqtt_camera_online())
        {
            ESP_LOGI(TAG, "Camera board offline, skipping picture");
            xSemaphoreGive(camera_shot_done);
            continue;
        }

#if CAMERA_TEST_IGNORE_MOTORS
        ESP_LOGI(TAG, "TEST: asking camera for a picture (not waiting for motors)");
        bool ok = hydro_mqtt_request_picture(CONFIG_HYDRO_CAMERA_TIMEOUT_S * 1000);
#else
        // Wait here while the water pump or a dosing pump/mixer is running.
        if (xSemaphoreTake(controling_water, pdMS_TO_TICKS(CAMERA_LOCK_WAIT_MS)) != pdTRUE)
        {
            ESP_LOGW(TAG, "Motors busy for too long, skipping picture");
            hydro_mqtt_event("warning", "\"msg\":\"camera skipped, motors busy\"");
            xSemaphoreGive(camera_shot_done);
            continue;
        }
        HLOG("Motors idle: asking camera for a picture");
        bool ok = hydro_mqtt_request_picture(CONFIG_HYDRO_CAMERA_TIMEOUT_S * 1000);
        motors_unlock();
#endif

        if (!ok)
        {
            hydro_mqtt_event("warning", "\"msg\":\"camera did not send a picture\"");
        }
        xSemaphoreGive(camera_shot_done);
    }
}
