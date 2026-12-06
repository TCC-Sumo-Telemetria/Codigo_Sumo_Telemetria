#define DECODE_SONY

#include <Arduino.h>
#include "GlobalDefs.hpp"
#include "Detectors.hpp"
#include "StateMachine.hpp"
#include "MotorHandler.hpp"
#include "FileHandler.hpp"
#include "NVSHandler.hpp"
#include "WiFiHandler.hpp"
#include "HTTPHandler.hpp"
#include "StrategyRunner.hpp"
#include "HallSensorHandler.hpp"
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <esp_littlefs.h>
#include <IRremote.hpp>


SemaphoreHandle_t motor_telemetry_semaphore;
EnemyDetector enemy_detector;
LineDetector line_detector;
StateMachine state_machine;
HallSensorHandler hall_handler;

wifi_sta_config_t sta_config = {
  WIFI_SSID,
  WIFI_PASS,
};

wifi_config_t wifi_config = {
  .sta = sta_config,
};

esp_http_client_config_t http_config = {
  .host = API_URL,
  .port = API_PORT,
  .path = "/",
  .query= "esp"
};

WiFiHandler wifi_handle;
HTTPHandler http_handle;

const esp_vfs_littlefs_conf_t vfs_config = {
  .base_path = "/littlefs",
  .partition_label = "storage",
  .format_if_mount_failed = true,
  .dont_mount = false,
  .grow_on_mount = true
};

HalfBridgePins hip_a_1 = {
  .hi_pin = AHI_1,
  .lo_pin = ALI_1,
};

HalfBridgePins hip_a_2 = {
  .hi_pin = AHI_2,
  .lo_pin = ALI_2,
};

HalfBridgePins hip_b_1 = {
  .hi_pin = BHI_1,
  .lo_pin = BLI_1,
};

HalfBridgePins hip_b_2 = {
  .hi_pin = BHI_2,
  .lo_pin = BLI_2,
};

MotorPins motor_a_pins = {
  .leg_a = hip_a_1,
  .leg_b = hip_b_1, 
  .dis_pin = -1
};

MotorPins motor_b_pins = {
  .leg_a = hip_a_2,
  .leg_b = hip_b_2, 
  .dis_pin = -1
};


Motor motor_a = {
  .pins = motor_a_pins,
  .unit = MCPWM_UNIT_0,
  .timer_a = MCPWM_TIMER_0,
  .timer_b = MCPWM_TIMER_1,
  .duty_cycle = 0,
};

Motor motor_b = {
  .pins = motor_b_pins,
  .unit = MCPWM_UNIT_1,
  .timer_a = MCPWM_TIMER_0,
  .timer_b = MCPWM_TIMER_1,
  .duty_cycle = 0,
};

mcpwm_config_t cfg = {
  .frequency = PWM_FREQ,
  .cmpr_a = CMPR_A,
  .cmpr_b = CMPR_B,
  .duty_mode = MCPWM_DUTY_MODE_0,
  .counter_mode = MCPWM_UP_COUNTER,
};

MotorHandler motor_handle = MotorHandler(&cfg, &motor_a, &motor_b);
StrategyRunner strategy_runner = StrategyRunner(&motor_handle);

NVSHandler qtr_info = NVSHandler("QTR");
FileHandler file_handle = FileHandler(&vfs_config);

TaskHandle_t motor_task_handle, sensing_task_handle, telemetry_task_handle, file_send_handle;

void SensorsTask(void *pvParameters);
void MotorsTask(void *pvParameters);
void TelemetryTask(void *pvParameters);
void FileSendTask(void *pvParameters);

char *write_buffer;
size_t buffer_cap = 32;

esp_err_t ReallocIfNotEnough(char **buf, size_t size_to_put);
esp_err_t PutTimestampInBuffer(char **buf);
esp_err_t PutRPMsInBuffer(char **buf);
esp_err_t PutEventBitsInBuffer(char **buf, EventBits_t bits, unsigned int size, bool is_last);
esp_err_t PutAllDataInBuffer(char **buf);

int64_t task_time_spent = 0;

void setup() {
  Serial.begin(115200);
  uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 2000) delay(10);
  Serial.setTxTimeoutMs(0);
  Serial.printf("Reset reason: %d\n", (int)esp_reset_reason());
  if (motor_handle.Init() != ESP_OK) Serial.println("Falha ao iniciar MCPWM");
  motor_telemetry_semaphore = xSemaphoreCreateMutex();
  Serial.println("Created semaphore");
  hall_handler =  HallSensorHandler();
  Serial.println("Created Hall Handler");
  disableCore0WDT();
  disableCore1WDT();
  Serial.println("Disabled core watchdogs");
  
  Serial.println("Started detectors");
  hall_handler.Init();
  Serial.println("Started strategy runner and hall sensor handler");
  enemy_detector.Init();
  Serial.println("Started Enemy Detector");
  line_detector.Init();
  Serial.println("Started Line Detector");
  state_machine = StateMachine(enemy_detector.event_group, line_detector.event_group);
  
  if (qtr_info.StartStorage(NVS_READWRITE) == ESP_OK){
    line_detector.Calibrate(QTRCalibrate::kCalibrate, qtr_info);
  }

  Serial.println("Calibrated sensors");
  IrReceiver.begin(IR_PIN, true, 21);
  IrReceiver.enableIRIn();
  file_handle.Mount();
  esp_littlefs_format("storage");

  xTaskCreatePinnedToCore(SensorsTask, "sensor_task", MAX_STACK_DEPTH, NULL, 1, &sensing_task_handle, 0);
  xTaskCreatePinnedToCore(MotorsTask, "motors_task", MAX_STACK_DEPTH, NULL, 1, &motor_task_handle, 1);
  xTaskCreatePinnedToCore(TelemetryTask, "telemetry_task", MAX_STACK_DEPTH, NULL, 1, &telemetry_task_handle, 1);
  if (file_handle.file == NULL){
    if (file_handle.OpenFile("data.csv", "w+") == ESP_OK){
      file_handle.Write("Timestamp,RPM1,RPM2,S1,S2,S3,S4,S5,S6,S7,QTR1,QTR2\n");
    }
    else Serial.println("Couldn't open file");
  }
  task_time_spent = esp_timer_get_time(); 
}

void loop() {
}

void SensorsTask(void *pvParameters){
  for (;;){
    if (IrReceiver.decode()){
      Serial.println(IrReceiver.decodedIRData.command);
      IrReceiver.resume();
      if (IrReceiver.decodedIRData.protocol == SONY) state_machine.ResolveIRReceiver(IrReceiver.decodedIRData.command);
    }
    if (state_machine.states.fight_state == FightState::kFighting){
      enemy_detector.Detect();
      line_detector.Detect();
      state_machine.UpdateState();
    }
  }
}

void MotorsTask(void *pvParameters){
  for (;;){
    if (xSemaphoreTake(motor_telemetry_semaphore, pdMS_TO_TICKS(0))){
      Serial.print("[TELEMETRY -> MOTORS] Time consumed through context switch: ");
      Serial.println(esp_timer_get_time() - task_time_spent);
      task_time_spent = esp_timer_get_time();
      Serial.println(esp_timer_get_time() - task_time_spent);
      if (state_machine.states.robot_task == RobotTask::kRunMatches &&
          state_machine.states.fight_state == FightState::kFighting){
        strategy_runner.RunStrategy(state_machine);
      }
      if (state_machine.states.fight_state == FightState::kStop){
        motor_handle.EmergencyStop();
        vTaskDelete(motor_task_handle);
      }
      Serial.print("[MOTORS] Time consumed on task execution: ");
      Serial.println(esp_timer_get_time() - task_time_spent);
      task_time_spent = esp_timer_get_time();
      xSemaphoreGive(motor_telemetry_semaphore);
    }
    else{
      if (state_machine.states.fight_state == FightState::kStop){
        motor_handle.EmergencyStop();
        vTaskDelete(motor_task_handle);
        return;
      }
      else Serial.println("Blocked by TelemetryTask.");
    }
    motor_handle.Update();
    static uint32_t n = 0;
    vTaskDelay(pdMS_TO_TICKS(1)); 
  }
}

void TelemetryTask(void *pvParameters){
  for (;;){
    if (xSemaphoreTake(motor_telemetry_semaphore, pdMS_TO_TICKS(0))){
      Serial.print("[MOTORS -> TELEMETRY] Time consumed through context switch: ");
      Serial.println(esp_timer_get_time() - task_time_spent);
      task_time_spent = esp_timer_get_time();
      if (state_machine.states.robot_task == RobotTask::kRunMatches && 
          state_machine.states.fight_state == FightState::kFighting){
        if (file_handle.file == NULL){
          if (file_handle.OpenFile("data.csv", "w+") == ESP_OK){
            file_handle.Write("Timestamp,RPM1,RPM2,S1,S2,S3,S4,S5,S6,S7,QTR1,QTR2\n");
          }
          else Serial.println("Couldn't open file");
        }
        // funções para escrita
        write_buffer = (char*) calloc(buffer_cap, sizeof(char));
        if (write_buffer != NULL) {
          if (PutAllDataInBuffer(&write_buffer) == ESP_OK){
            if (file_handle.Write(write_buffer) == ESP_OK) Serial.print("Written data from buffer: ");
            else Serial.print("Coudn't write from buffer: ");
            Serial.println(write_buffer);
            free(write_buffer);
          }
        }
      }
      else if (state_machine.states.fight_state == FightState::kStop){
        if (file_handle.CloseFile() == ESP_OK) Serial.println("Closed file");
        Serial.println("Kills task");
        // passar o controle para a tarefa de wifi
        xTaskCreatePinnedToCore(FileSendTask, "file_send_task", MAX_STACK_DEPTH, NULL, 1, &file_send_handle, 1);
        xSemaphoreGive(motor_telemetry_semaphore);
        vTaskDelete(NULL);
      }
      Serial.print("[TELEMETRY] Time consumed on task execution: ");
      Serial.println(esp_timer_get_time() - task_time_spent);
      task_time_spent = esp_timer_get_time();
      xSemaphoreGive(motor_telemetry_semaphore);
    }
    else{
      if (state_machine.states.fight_state == FightState::kStop){
        if (file_handle.CloseFile() == ESP_OK) Serial.println("Closed file");
        Serial.println("Kills task");
        xTaskCreatePinnedToCore(FileSendTask, "file_send_task", MAX_STACK_DEPTH, NULL, 1, &file_send_handle, 1);
        vTaskDelete(telemetry_task_handle);
      }
      else Serial.println("Blocked by Motors Task");
    }
    vTaskDelay(pdMS_TO_TICKS(1));
  }
}

void FileSendTask(void *pvParameters){
  Serial.println("Entered WiFi task");  
  if (state_machine.states.robot_task == RobotTask::kSendData && 
      state_machine.states.fight_state == FightState::kStop){
    if (file_handle.OpenFile("data.csv", "r+") == ESP_OK){
      Serial.println("Trying to send data...");
      wifi_handle = WiFiHandler(&wifi_config);
      if (wifi_handle.Connect() == ESP_OK){
        http_handle = HTTPHandler(&http_config);
        char *buf = file_handle.EncodeFileToBase64();
        char *send_buf = (char *) calloc(strlen(buf) + 30, sizeof(char));
        if (buf == NULL || send_buf == NULL) {
          Serial.println("Couldn't adjust buffer ");
        }
        else{
          strcat(send_buf, "{\"sensors\": \"");
          strcat(send_buf, buf);
          strcat(send_buf, "\" }");
          Serial.println(send_buf);
          if (http_handle.SendTelemetryData(send_buf) == ESP_OK){
            Serial.println("Sent all correctly! Unmounting file system and terminating program...");
          }
          http_handle.EndSession();
          file_handle.CloseFile();
          free(buf);
          free(send_buf);
        }
      }
      else{
        Serial.println("Failed to connect. Big whup.");
      }
    }
    else{
      Serial.println("Failed to open file in read mode. Oh well.");
    }

    file_handle.Unmount();
    vTaskDelete(file_send_handle);
  }
}

esp_err_t ReallocIfNotEnough(char **buf, size_t size_to_put){
  size_t len = strlen(*buf);
  if (len + size_to_put + 1 < buffer_cap) return ESP_OK;
  
  while(buffer_cap < len + size_to_put + 1) buffer_cap *= 2;

  char *new_buf = (char*) realloc(*buf, buffer_cap);
  if (new_buf == NULL) return ESP_FAIL;
  *buf = new_buf;
  return ESP_OK;
}

esp_err_t PutTimestampInBuffer(char **buf){
  char *tmp = (char*) malloc(sizeof(long)*8 + 2);
  if (tmp == NULL) return ESP_FAIL;
  int n = sprintf(tmp, "%ld,", millis() - state_machine.start_time);
  if (ReallocIfNotEnough(buf, (size_t)n) != ESP_OK) return ESP_FAIL;
  strcat(*buf, tmp);
  free(tmp);
  return ESP_OK;
}

esp_err_t PutRPMsInBuffer(char **buf){
  std::pair<unsigned int, unsigned int> measurements = hall_handler.CalculateRPM(state_machine.start_time);
  Serial.print("RPM 1: ");
  Serial.println(measurements.first);
  Serial.print("RPM 2: ");
  Serial.println(measurements.second);
  char *tmp = (char*) malloc(sizeof(unsigned int) * 4 + 2);
  if (tmp == NULL) return ESP_FAIL;
  int n = sprintf(tmp, "%u,", measurements.first);
  if (ReallocIfNotEnough(buf, (size_t)n) != ESP_OK) return ESP_FAIL;
  strcat(*buf, tmp);
  
  n = sprintf(tmp, "%u,", measurements.second);
  if (ReallocIfNotEnough(buf, (size_t)n) != ESP_OK) return ESP_FAIL;
  strcat(*buf, tmp);
  free(tmp);
  return ESP_OK;
}

esp_err_t PutEventBitsInBuffer(char **buf, EventBits_t bits, unsigned int size, bool is_last){
  if (ReallocIfNotEnough(buf, (size_t)size*2) != ESP_OK) return ESP_FAIL;
  int test_bit = 0;
  while (test_bit < size){
    if (bits & 0x01){
      strcat(*buf, "1");
    }
    else{
      strcat(*buf, "0");
    }
    ++test_bit;
    bits = bits >> 1;
    if (!is_last || test_bit < size){
      strcat(*buf, ",");
    }
    else{
      strcat(*buf, "\n");
    }
  }
  return ESP_OK;
}

esp_err_t PutAllDataInBuffer(char **buf){
  if (PutTimestampInBuffer(buf) != ESP_OK) return ESP_FAIL;
  if (PutRPMsInBuffer(buf) != ESP_OK) return ESP_FAIL;
  if (PutEventBitsInBuffer(buf, xEventGroupGetBits(enemy_detector.event_group), 7, false) != ESP_OK) return ESP_FAIL;
  if (PutEventBitsInBuffer(buf, xEventGroupGetBits(line_detector.event_group), 2, true) != ESP_OK) return ESP_FAIL;
  return ESP_OK;
}