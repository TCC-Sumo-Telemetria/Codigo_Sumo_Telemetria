#ifndef LIB_MOTOR_HANDLER_HPP_
#define LIB_MOTOR_HANDLER_HPP_

#include "driver/mcpwm.h"
#include "soc/mcpwm_periph.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <Arduino.h>

enum class Direction : unsigned char {
  kForward,
  kBackward,
  kNone
};

typedef struct HalfBridgePins {
  uint8_t hi_pin;  // AHI ou BHI
  uint8_t lo_pin;  // ALI ou BLI
} HalfBridgePins;

typedef struct MotorPins {
  HalfBridgePins leg_a;  // AHI / ALI
  HalfBridgePins leg_b;  // BHI / BLI
  int8_t dis_pin;        // pino DIS do HIP4081A (-1 se nao utilizado)
} MotorPins;

typedef struct Motor {
  MotorPins pins;
  mcpwm_unit_t unit;     // unidade MCPWM do motor
  mcpwm_timer_t timer_a; // timer da perna A
  mcpwm_timer_t timer_b; // timer da perna B
  float duty_cycle;      // modulo do duty atual [0, kMaxDuty]
  Direction dir;
} Motor;

class MotorHandler {
  private:
    mcpwm_config_t* cfg = nullptr;
    Motor* motor_a = nullptr;
    Motor* motor_b = nullptr;
    bool enabled = false;
    float target_a_ = 0, target_b_ = 0;
    Direction tdir_a_ = Direction::kNone, tdir_b_ = Direction::kNone;

    esp_err_t InitLeg(mcpwm_unit_t unit, mcpwm_timer_t timer, HalfBridgePins pins);
    esp_err_t InitMotor(Motor* motor);
    void StepMotor(Motor* m, float target, Direction tdir);
    void ApplyOutputs(Motor* motor);
    void SetEnabled(bool enable);
    void RampBoth(float target_a, float target_b);

  public:
    MotorHandler() = default;
    MotorHandler(mcpwm_config_t* cfg, Motor* motor_a, Motor* motor_b);
    esp_err_t Init();
    void SetTarget(float duty_left, Direction dir_left, float duty_right, Direction dir_right);
    void Update();        // um passo por chamada
    void EmergencyStop(); // sem rampa
    void SetDutyCycles(float duty_left, Direction dir_left, float duty_right, Direction dir_right);
};

#endif
