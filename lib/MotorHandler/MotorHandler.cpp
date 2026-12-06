#include "MotorHandler.hpp"

namespace {
  constexpr float kMaxDuty = 95.0f;
  constexpr float kRampStep = 5.0f;
  constexpr TickType_t kRampDelay = pdMS_TO_TICKS(5);
  constexpr uint32_t kDeadTimeTicks = 10;
  constexpr uint32_t kBootstrapChargeMs = 10;

  inline mcpwm_io_signals_t HiSignal(mcpwm_timer_t timer) {
    return static_cast<mcpwm_io_signals_t>(MCPWM0A + 2 * static_cast<int>(timer));
  }

  inline mcpwm_io_signals_t LoSignal(mcpwm_timer_t timer) {
    return static_cast<mcpwm_io_signals_t>(MCPWM0B + 2 * static_cast<int>(timer));
  }

  inline float StepToward(float current, float target) {
    if (current < target) return fminf(current + kRampStep, target);
    if (current > target) return fmaxf(current - kRampStep, target);
    return current;
  }

  inline float Sanitize(float duty, Direction dir) {
    if (dir == Direction::kNone || !(duty > 0.0f)) return 0.0f;  // trata NaN tambem
    return fminf(duty, kMaxDuty);
  }
}

MotorHandler::MotorHandler(mcpwm_config_t* cfg, Motor* motor_a, Motor* motor_b){
  this->cfg = cfg;
  this->motor_a = motor_a;
  this->motor_b = motor_b;
}

esp_err_t MotorHandler::InitLeg(mcpwm_unit_t unit, mcpwm_timer_t timer, HalfBridgePins pins){
  esp_err_t err = mcpwm_gpio_init(unit, HiSignal(timer), pins.hi_pin);
  if (err != ESP_OK) return err;
  err = mcpwm_gpio_init(unit, LoSignal(timer), pins.lo_pin);
  if (err != ESP_OK) return err;

  mcpwm_config_t local = *cfg;
  local.cmpr_a = 0.0f;
  local.cmpr_b = 0.0f;
  local.duty_mode = MCPWM_DUTY_MODE_0;

  err = mcpwm_init(unit, timer, &local);
  if (err != ESP_OK) return err;

  err = mcpwm_deadtime_enable(unit, timer, MCPWM_ACTIVE_HIGH_COMPLIMENT_MODE,
                              kDeadTimeTicks, kDeadTimeTicks);
  if (err != ESP_OK) return err;

  return mcpwm_set_duty(unit, timer, MCPWM_OPR_A, 0.0f);
}

esp_err_t MotorHandler::InitMotor(Motor* motor){
  esp_err_t err = InitLeg(motor->unit, motor->timer_a, motor->pins.leg_a);
  if (err != ESP_OK) return err;
  err = InitLeg(motor->unit, motor->timer_b, motor->pins.leg_b);
  if (err != ESP_OK) return err;
  motor->duty_cycle = 0.0f;
  motor->dir = Direction::kNone;
  return ESP_OK;
}

esp_err_t MotorHandler::Init(){
  if (cfg == nullptr || motor_a == nullptr || motor_b == nullptr){
    return ESP_ERR_INVALID_STATE;
  }

  Motor* motors[] = {motor_a, motor_b};

  // Mantem o driver desabilitado enquanto o MCPWM e configurado.
  // Recomendado: pull-up externo em DIS para cobrir o periodo de boot.
  for (Motor* m : motors){
    if (m->pins.dis_pin >= 0){
      pinMode(m->pins.dis_pin, OUTPUT);
      digitalWrite(m->pins.dis_pin, HIGH);
    }
  }

  for (Motor* m : motors){
    esp_err_t err = InitMotor(m);
    if (err != ESP_OK) return err;
  }

  enabled = false;
  SetEnabled(true);  // low-sides ligados (duty 0) -> bootstrap carrega
  return ESP_OK;
}

void MotorHandler::SetEnabled(bool enable){
  Motor* motors[] = {motor_a, motor_b};
  for (Motor* m : motors){
    if (m->pins.dis_pin >= 0){
      digitalWrite(m->pins.dis_pin, enable ? LOW : HIGH);
    }
  }
  enabled = enable;
  if (enable){
    vTaskDelay(pdMS_TO_TICKS(kBootstrapChargeMs));
  }
}

void MotorHandler::ApplyOutputs(Motor* motor){
  float duty_a = 0.0f;
  float duty_b = 0.0f;
  if (motor->dir == Direction::kForward){
    duty_a = motor->duty_cycle;
  }
  else if (motor->dir == Direction::kBackward){
    duty_b = motor->duty_cycle;
  }
  // Apenas OPR_A de cada timer: OPR_B (low-side) e gerado pelo dead-time.
  mcpwm_set_duty(motor->unit, motor->timer_a, MCPWM_OPR_A, duty_a);
  mcpwm_set_duty(motor->unit, motor->timer_b, MCPWM_OPR_A, duty_b);
}

void MotorHandler::SetTarget(float duty_left, Direction dir_left,
                             float duty_right, Direction dir_right){
  if (!enabled) SetEnabled(true);
  target_a_ = Sanitize(duty_left, dir_left);   tdir_a_ = dir_left;
  target_b_ = Sanitize(duty_right, dir_right); tdir_b_ = dir_right;
}

void MotorHandler::StepMotor(Motor* m, float target, Direction tdir){
  if (m->dir != tdir){
    // precisa trocar de direção: desce até 0 primeiro
    m->duty_cycle = StepToward(m->duty_cycle, 0.0f);
    if (m->duty_cycle == 0.0f) m->dir = tdir;
  } else {
    m->duty_cycle = StepToward(m->duty_cycle, target);
  }
  ApplyOutputs(m);
}

void MotorHandler::Update(){
  StepMotor(motor_a, target_a_, tdir_a_);
  StepMotor(motor_b, target_b_, tdir_b_);
}

// Rampa os dois motores simultaneamente ate os duties alvo (direcao inalterada).
void MotorHandler::RampBoth(float target_a, float target_b){
  while (motor_a->duty_cycle != target_a || motor_b->duty_cycle != target_b){
    motor_a->duty_cycle = StepToward(motor_a->duty_cycle, target_a);
    motor_b->duty_cycle = StepToward(motor_b->duty_cycle, target_b);
    ApplyOutputs(motor_a);
    ApplyOutputs(motor_b);
    vTaskDelay(kRampDelay);
  }
}

void MotorHandler::SetDutyCycles(float duty_left, Direction dir_left, float duty_right, Direction dir_right){
  if (!enabled){
    SetEnabled(true);
  }

  const float target_a = Sanitize(duty_left, dir_left);
  const float target_b = Sanitize(duty_right, dir_right);

  // Fase 1: motores que mudam de direcao descem ate 0; os demais ja vao ao alvo.
  const bool change_a = (dir_left != motor_a->dir);
  const bool change_b = (dir_right != motor_b->dir);
  RampBoth(change_a ? 0.0f : target_a, change_b ? 0.0f : target_b);

  // Troca de direcao com duty em 0 (nenhum high-side conduzindo).
  if (change_a){
    motor_a->dir = dir_left;
    ApplyOutputs(motor_a);
  }
  if (change_b){
    motor_b->dir = dir_right;
    ApplyOutputs(motor_b);
  }

  // Fase 2: sobe ate o alvo final.
  RampBoth(target_a, target_b);
}

void MotorHandler::EmergencyStop(){
  target_a_ = target_b_ = 0.0f;
  tdir_a_ = tdir_b_ = Direction::kNone;
  motor_a->duty_cycle = motor_b->duty_cycle = 0.0f;
  motor_a->dir = motor_b->dir = Direction::kNone;
  ApplyOutputs(motor_a);
  ApplyOutputs(motor_b);
}