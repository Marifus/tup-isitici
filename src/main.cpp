#include <Arduino.h>
#include <WiFi.h>
#include <Adafruit_MAX31865.h>
#include "pid.hpp"

#define SSR_CONTROL_PIN 7
#define TUBE1_MAX_CS    8
#define TUBE2_MAX_CS    9

// 4 adet MAX6675 Termokupl CS pinleri (Isıtıcı sıcaklıkları)
#define HEATER_TC1_CS   4
#define HEATER_TC2_CS   5
#define HEATER_TC3_CS   6
#define HEATER_TC4_CS   13

#define SPI1_SCK_PIN    10
#define SPI1_MISO_PIN   11
#define SPI1_MOSI_PIN   12

#define R_REFERENCE     4700.0
#define R_NOMINAL       1000.0

// Güvenlik Limitleri (Varsayılan Değerler)
double emergency_high_temp_heater = 40.0;    // Isıtıcı aşırı ısınırsa
double emergency_high_temp_tube   = 35.0;    // Tüp aşırı ısınırsa
double emergency_low_temp         = -200.0;  // Sensör bağlantıları kopup düşük sıcaklık verirse

double heater_max_setpoint        = 35.0;    // Isıtıcının hedefleyebileceği maksimum sıcaklık
#define CONTROL_DUTY_CYCLE_MS       1000    // SSR kontorlcüsünün aç-kapa duty-cycle'ı
#define CONTROL_DUTY_BLOCK_MS       20      // SSR kontrolcüsünde açık-kapalı blok boyutu

Adafruit_MAX31865 tube1_thermo = Adafruit_MAX31865(TUBE1_MAX_CS);
Adafruit_MAX31865 tube2_thermo = Adafruit_MAX31865(TUBE2_MAX_CS);

const uint8_t HEATER_TC_CS_PINS[4] = {
  HEATER_TC1_CS, HEATER_TC2_CS, HEATER_TC3_CS, HEATER_TC4_CS
};

// Donanımsal SPI üzerinden MAX6675 okuma (Mode 0, max 4 MHz)
double readMAX6675(uint8_t cs_pin) {
  uint16_t raw = 0;
  SPI.beginTransaction(SPISettings(4000000, MSBFIRST, SPI_MODE0));
  digitalWrite(cs_pin, LOW);
  delayMicroseconds(1);
  raw = SPI.transfer16(0x0000);
  digitalWrite(cs_pin, HIGH);
  SPI.endTransaction();

  // D2 biti 1 ise termokupl kopuktur
  if (raw & 0x0004) {
    return NAN;
  }
  return ((raw >> 3) & 0x0FFF) * 0.25;
}


double tube_setpoint   = 20.0;
double tube_input      = 0.0;
double heater_setpoint = 20.0;
double Kp_outer = 4.5, Ki_outer = 0.10, Kd_outer = 0.0;

double heater_input  = 0.0;
double pid_ssr_out   = 0.0;
uint32_t ssr_output  = 0;
double Kp_inner = 200.0, Ki_inner = 4.0, Kd_inner = 20.0;
double u_ff = 0.0;

double tube_temp = 0.0, heater_temp = 0.0;
double tube_temps[2] = {0.0, 0.0};
double heater_tc_temps[4] = {0.0, 0.0, 0.0, 0.0};
bool emergency_shutdown = false;
bool manual_estop = false;

PID outer_tube_pid(&tube_input, &heater_setpoint, &tube_setpoint,
                   Kp_outer, Ki_outer, Kd_outer, NORMAL,
                   tube_setpoint, heater_max_setpoint);

PID inner_heater_pid(&heater_input, &pid_ssr_out, &heater_setpoint,
                     Kp_inner, Ki_inner, Kd_inner, NORMAL,
                     0.0, CONTROL_DUTY_CYCLE_MS);

SemaphoreHandle_t heaterDataMutex;
SemaphoreHandle_t calculatedPIDMutex;
SemaphoreHandle_t paramsMutex;

void TaskPullData(void *pvParameters);
void TaskCalculatePID(void *pvParameters);
void TaskSSRControl(void *pvParameters);
void TaskSerial(void *pvParameters);

void setup() {
  WiFi.mode(WIFI_OFF);
  btStop();

  Serial.begin(115200);

  pinMode(SSR_CONTROL_PIN, OUTPUT);
  digitalWrite(SSR_CONTROL_PIN, LOW);

  pinMode(TUBE1_MAX_CS, OUTPUT);
  digitalWrite(TUBE1_MAX_CS, HIGH);
  pinMode(TUBE2_MAX_CS, OUTPUT);
  digitalWrite(TUBE2_MAX_CS, HIGH);

  for (uint8_t i = 0; i < 4; i++) {
    pinMode(HEATER_TC_CS_PINS[i], OUTPUT);
    digitalWrite(HEATER_TC_CS_PINS[i], HIGH);
  }

  SPI.begin(SPI1_SCK_PIN, SPI1_MISO_PIN, SPI1_MOSI_PIN);

  outer_tube_pid.SetIntegralUnlockThreshold(1.5);
  inner_heater_pid.SetIntegralUnlockThreshold(2.0);

  tube1_thermo.begin(MAX31865_2WIRE);
  tube1_thermo.enable50Hz(true);
  tube2_thermo.begin(MAX31865_2WIRE);
  tube2_thermo.enable50Hz(true);

  Serial.println("tick_ms,heater_sp,heater_temp,tube_temp,ssr_ms,estop,tube1,tube2,tc1,tc2,tc3,tc4");

  heaterDataMutex    = xSemaphoreCreateMutex();
  calculatedPIDMutex = xSemaphoreCreateMutex();
  paramsMutex        = xSemaphoreCreateMutex();

  xTaskCreatePinnedToCore(TaskPullData,     "Pull_Data_Task",   4096, NULL, 2, NULL, 1);
  xTaskCreatePinnedToCore(TaskCalculatePID, "Heater_PID_Task",  4096, NULL, 3, NULL, 1);
  xTaskCreatePinnedToCore(TaskSSRControl,   "SSR_Control_Task", 4096, NULL, 4, NULL, 1);
  xTaskCreatePinnedToCore(TaskSerial,       "Serial_Task",      4096, NULL, 1, NULL, 0);
}

void loop() {
  vTaskDelete(NULL);
}

void TaskPullData(void *pvParameters) {
  TickType_t xLastWakeTime = xTaskGetTickCount();
  const TickType_t xFrequency = pdMS_TO_TICKS(250);
  double heater_temp_buffer = 0.0, tube_temp_buffer = 0.0;

  for (;;) {
    // 1. 2 adet PT1000 (MAX31865)
    double t1 = tube1_thermo.temperature(R_NOMINAL, R_REFERENCE);
    double t2 = tube2_thermo.temperature(R_NOMINAL, R_REFERENCE);

    // 2. 4 adet Termokupl (MAX6675)
    double tc_temps[4];
    for (uint8_t i = 0; i < 4; i++) {
      tc_temps[i] = readMAX6675(HEATER_TC_CS_PINS[i]);
    }

    double high_heater_lim = 35.0, high_tube_lim = 35.0, low_lim = -200.0;
    bool estop_manual = false;
    if (xSemaphoreTake(paramsMutex, portMAX_DELAY) == pdTRUE) {
      high_heater_lim = emergency_high_temp_heater;
      high_tube_lim   = emergency_high_temp_tube;
      low_lim         = emergency_low_temp;
      estop_manual    = manual_estop;
      xSemaphoreGive(paramsMutex);
    }

    // Tüp sensörlerini değerlendir (en az 1 sağlam sensör gerekli)
    double tube_sum = 0.0;
    uint8_t valid_tube_count = 0;
    bool tube_overtemp = false;
    double t_arr[2] = {t1, t2};
    for (uint8_t i = 0; i < 2; i++) {
      if (!isnan(t_arr[i]) && t_arr[i] > low_lim) {
        if (t_arr[i] >= high_tube_lim) {
          tube_overtemp = true;
        }
        tube_sum += t_arr[i];
        valid_tube_count++;
      }
    }
    bool tube_fault = (valid_tube_count < 1) || tube_overtemp;
    tube_temp_buffer = (valid_tube_count >= 1) ? (tube_sum / valid_tube_count) : NAN;

    // Isıtıcı sensörlerini değerlendir (en az 2 sağlam sensör gerekli)
    double heater_sum = 0.0;
    uint8_t valid_heater_count = 0;
    bool heater_overtemp = false;
    for (uint8_t i = 0; i < 4; i++) {
      if (!isnan(tc_temps[i]) && tc_temps[i] > low_lim) {
        if (tc_temps[i] >= high_heater_lim) {
          heater_overtemp = true;
        }
        heater_sum += tc_temps[i];
        valid_heater_count++;
      }
    }
    bool heater_fault = (valid_heater_count < 2) || heater_overtemp;
    heater_temp_buffer = (valid_heater_count >= 2) ? (heater_sum / valid_heater_count) : NAN;

    if (estop_manual || tube_fault || heater_fault) {
      emergency_shutdown = true;
      digitalWrite(SSR_CONTROL_PIN, LOW);
    }

    if (xSemaphoreTake(heaterDataMutex, portMAX_DELAY) == pdTRUE) {
      heater_temp = heater_temp_buffer;
      tube_temp   = tube_temp_buffer;
      tube_temps[0] = t1;
      tube_temps[1] = t2;
      for (uint8_t i = 0; i < 4; i++) {
        heater_tc_temps[i] = tc_temps[i];
      }
      xSemaphoreGive(heaterDataMutex);
    }

    vTaskDelayUntil(&xLastWakeTime, xFrequency);
  }
}

void TaskCalculatePID(void *pvParameters) {
  TickType_t xLastWakeTime = xTaskGetTickCount();
  const TickType_t xFrequency = pdMS_TO_TICKS(1000);
  uint8_t outer_loop_divider = 0;
  inner_heater_pid.SetConstantAdd(u_ff);

  for (;;) {
    if (xSemaphoreTake(heaterDataMutex, portMAX_DELAY) == pdTRUE) {
      tube_input   = tube_temp;
      heater_input = heater_temp;
      xSemaphoreGive(heaterDataMutex);
    }

    double high_heater_lim = 35.0, high_tube_lim = 35.0, low_lim = -200.0;
    double local_tube_sp = 20.0, local_heater_max_sp = 30.0;
    bool estop_manual = false;

    if (xSemaphoreTake(paramsMutex, portMAX_DELAY) == pdTRUE) {
      high_heater_lim     = emergency_high_temp_heater;
      high_tube_lim       = emergency_high_temp_tube;
      low_lim             = emergency_low_temp;
      local_tube_sp       = tube_setpoint;
      local_heater_max_sp = heater_max_setpoint;
      estop_manual        = manual_estop;

      outer_tube_pid.SetTunings(Kp_outer, Ki_outer, Kd_outer);
      outer_tube_pid.SetOutputLimits(local_tube_sp, local_heater_max_sp);
      inner_heater_pid.SetTunings(Kp_inner, Ki_inner, Kd_inner);
      inner_heater_pid.SetConstantAdd(u_ff);
      xSemaphoreGive(paramsMutex);
    }

    if (emergency_shutdown) {
      if (!estop_manual &&
          tube_input   < high_tube_lim   &&
          heater_input < high_heater_lim &&
          tube_input   > low_lim         &&
          heater_input > low_lim) {
        emergency_shutdown = false;
      }
    }

    if (!emergency_shutdown) {
      // 1. Dış Döngü (Her 2 saniyede bir çalışır: Tüp -> Isıtıcı Hedefi)
      if (outer_loop_divider == 0) {
        outer_tube_pid.CalculatePID();
        heater_setpoint = constrain(heater_setpoint, local_tube_sp, local_heater_max_sp);
      }
      outer_loop_divider = (outer_loop_divider + 1) % 2;

      // 2. İç Döngü (Her 1 saniyede bir çalışır: Isıtıcı -> SSR ms)
      inner_heater_pid.CalculatePID();
      double raw_ssr = constrain(pid_ssr_out, 0.0, (double)CONTROL_DUTY_CYCLE_MS);

      if (xSemaphoreTake(calculatedPIDMutex, portMAX_DELAY) == pdTRUE) {
        ssr_output = (uint32_t)raw_ssr;
        xSemaphoreGive(calculatedPIDMutex);
      }
    } else {
      if (xSemaphoreTake(calculatedPIDMutex, portMAX_DELAY) == pdTRUE) {
        ssr_output = 0;
        xSemaphoreGive(calculatedPIDMutex);
      }
    }

    vTaskDelayUntil(&xLastWakeTime, xFrequency);
  }
}

void TaskSSRControl(void *pvParameters) {
  TickType_t xLastWakeTime = xTaskGetTickCount();
  const TickType_t xBlockFrequency = pdMS_TO_TICKS(CONTROL_DUTY_BLOCK_MS);

  uint32_t elapsed_ms = 0;
  uint32_t active_window_target_ms = 0;

  for (;;) {
    if (elapsed_ms == 0) {
      if (xSemaphoreTake(calculatedPIDMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
        active_window_target_ms = ssr_output;
        xSemaphoreGive(calculatedPIDMutex);
      }
    }

    if (!emergency_shutdown && (elapsed_ms < active_window_target_ms)) {
      digitalWrite(SSR_CONTROL_PIN, HIGH);
    } else {
      digitalWrite(SSR_CONTROL_PIN, LOW);
    }

    elapsed_ms += CONTROL_DUTY_BLOCK_MS;
    if (elapsed_ms >= CONTROL_DUTY_CYCLE_MS) {
      elapsed_ms = 0;
    }

    vTaskDelayUntil(&xLastWakeTime, xBlockFrequency);
  }
}

void processSerialCommand(String cmd) {
  cmd.trim();
  if (cmd.length() == 0) return;

  if (cmd.equalsIgnoreCase("get")) {
    if (xSemaphoreTake(paramsMutex, portMAX_DELAY) == pdTRUE) {
      Serial.print("PARAMS:");
      Serial.print(" kp_out=");       Serial.print(Kp_outer, 4);
      Serial.print(" ki_out=");       Serial.print(Ki_outer, 4);
      Serial.print(" kd_out=");       Serial.print(Kd_outer, 4);
      Serial.print(" kp_in=");        Serial.print(Kp_inner, 4);
      Serial.print(" ki_in=");        Serial.print(Ki_inner, 4);
      Serial.print(" kd_in=");        Serial.print(Kd_inner, 4);
      Serial.print(" u_ff=");         Serial.print(u_ff, 4);
      Serial.print(" sp=");           Serial.print(tube_setpoint, 2);
      Serial.print(" heater_max=");   Serial.print(heater_max_setpoint, 2);
      Serial.print(" estop_heater="); Serial.print(emergency_high_temp_heater, 2);
      Serial.print(" estop_tube=");   Serial.print(emergency_high_temp_tube, 2);
      Serial.print(" estop_low=");    Serial.print(emergency_low_temp, 2);
      Serial.print(" estop=");        Serial.println(manual_estop ? 1 : 0);
      xSemaphoreGive(paramsMutex);
    }
    return;
  }

  int eqIdx = cmd.indexOf('=');
  if (eqIdx <= 0) {
    Serial.print("ERR: unknown command: ");
    Serial.println(cmd);
    return;
  }

  String key = cmd.substring(0, eqIdx);
  String valStr = cmd.substring(eqIdx + 1);
  key.trim();
  key.toLowerCase();
  valStr.trim();
  double val = valStr.toDouble();

  bool updated = true;
  if (xSemaphoreTake(paramsMutex, portMAX_DELAY) == pdTRUE) {
    if      (key == "kp_out")       Kp_outer = val;
    else if (key == "ki_out")       Ki_outer = val;
    else if (key == "kd_out")       Kd_outer = val;
    else if (key == "kp_in")        Kp_inner = val;
    else if (key == "ki_in")        Ki_inner = val;
    else if (key == "kd_in")        Kd_inner = val;
    else if (key == "u_ff")         u_ff = val;
    else if (key == "sp")           tube_setpoint = val;
    else if (key == "heater_max")   heater_max_setpoint = val;
    else if (key == "estop_heater") emergency_high_temp_heater = val;
    else if (key == "estop_tube")   emergency_high_temp_tube = val;
    else if (key == "estop_low")    emergency_low_temp = val;
    else if (key == "estop") {
      manual_estop = (val != 0.0);
      if (manual_estop) {
        emergency_shutdown = true;
        digitalWrite(SSR_CONTROL_PIN, LOW);
      }
    } else {
      updated = false;
    }
    xSemaphoreGive(paramsMutex);
  }

  if (updated) {
    Serial.print("OK: ");
    Serial.print(key);
    Serial.print("=");
    Serial.println(val, 4);
  } else {
    Serial.print("ERR: unknown key: ");
    Serial.println(key);
  }
}

void TaskSerial(void *pvParameters) {
  TickType_t xLastWakeTime = xTaskGetTickCount();
  const TickType_t xFrequency = pdMS_TO_TICKS(250);

  double heater_temp_b, heater_sp_b, tube_temp_b;
  double tube_temps_b[2], tc_temps_b[4];
  uint8_t estop_b;
  uint32_t tick, ssr_b;
  String rxBuffer = "";

  for (;;) {
    while (Serial.available() > 0) {
      char c = (char)Serial.read();
      if (c == '\n') {
        processSerialCommand(rxBuffer);
        rxBuffer = "";
      } else if (c != '\r') {
        if (rxBuffer.length() < 128) {
          rxBuffer += c;
        }
      }
    }
    if (xSemaphoreTake(heaterDataMutex, portMAX_DELAY) == pdTRUE) {
      tick          = (uint32_t)xTaskGetTickCount();
      heater_temp_b = heater_temp;
      tube_temp_b   = tube_temp;
      tube_temps_b[0] = tube_temps[0];
      tube_temps_b[1] = tube_temps[1];
      for (uint8_t i = 0; i < 4; i++) {
        tc_temps_b[i] = heater_tc_temps[i];
      }
      estop_b       = emergency_shutdown ? 1 : 0;
      xSemaphoreGive(heaterDataMutex);
    }

    if (xSemaphoreTake(calculatedPIDMutex, portMAX_DELAY) == pdTRUE) {
      heater_sp_b = heater_setpoint;
      ssr_b       = ssr_output;
      xSemaphoreGive(calculatedPIDMutex);
    }

    Serial.print(tick);
    Serial.print(',');
    Serial.print(heater_sp_b, 2);
    Serial.print(',');
    Serial.print(heater_temp_b, 2);
    Serial.print(',');
    Serial.print(tube_temp_b, 2);
    Serial.print(',');
    Serial.print(ssr_b);
    Serial.print(',');
    Serial.print(estop_b);
    Serial.print(',');
    Serial.print(tube_temps_b[0], 2);
    Serial.print(',');
    Serial.print(tube_temps_b[1], 2);
    Serial.print(',');
    Serial.print(tc_temps_b[0], 2);
    Serial.print(',');
    Serial.print(tc_temps_b[1], 2);
    Serial.print(',');
    Serial.print(tc_temps_b[2], 2);
    Serial.print(',');
    Serial.println(tc_temps_b[3], 2);

    vTaskDelayUntil(&xLastWakeTime, xFrequency);
  }
}