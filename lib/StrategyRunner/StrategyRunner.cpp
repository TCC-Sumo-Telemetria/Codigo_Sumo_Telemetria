#include "StrategyRunner.hpp"

StrategyRunner::StrategyRunner(MotorHandler *mh){
  motor_handle = mh;
}

void StrategyRunner::RunStrategy(StateMachine &state_machine){
  switch (state_machine.states.strategy){
    case Strategy::kSearchLeft:
      SearchLeft(state_machine);
      break;
    case Strategy::kSearchRight:
      SearchRight(state_machine);
      break;
    case Strategy::kFollowEnemy:
      FollowEnemy(state_machine);
      break;
  }
}

void StrategyRunner::SearchLeft(StateMachine &state_machine){
  state_machine.UpdateState();
  if (state_machine.states.sensor_state == SensorState::kNone && state_machine.states.fight_state == FightState::kFighting){
    motor_handle->SetTarget(60, Direction::kBackward, 60, Direction::kForward);
  }
  else{
    if (state_machine.states.fight_state == FightState::kFighting){
      FollowEnemy(state_machine);
    }
  }
}

void StrategyRunner::SearchRight(StateMachine &state_machine){
  state_machine.UpdateState();
  if (state_machine.states.sensor_state == SensorState::kNone && state_machine.states.fight_state == FightState::kFighting){
    motor_handle->SetTarget(60, Direction::kForward, 60, Direction::kBackward);
  }
  else{
    if (state_machine.states.fight_state == FightState::kFighting){
      FollowEnemy(state_machine);
    }
  }
}

void StrategyRunner::FollowEnemy(StateMachine &state_machine){
  if (state_machine.states.fight_state == FightState::kFighting){
    state_machine.UpdateState();
    if (state_machine.states.qtr_state != QTRState::kNone){
      switch (state_machine.states.qtr_state){
        case QTRState::kLeft:
          motor_handle->SetTarget(80, Direction::kBackward, 80, Direction::kForward);
          break;
        case QTRState::kRight:
          motor_handle->SetTarget(80, Direction::kForward, 80, Direction::kBackward);
          break;
        case QTRState::kBoth:
          motor_handle->SetTarget(80, Direction::kBackward, 80, Direction::kBackward);
          break;
      }
    }
    else{
      switch (state_machine.states.sensor_state){
        case SensorState::kFront:
          motor_handle->SetTarget(100, Direction::kBackward, 100, Direction::kBackward);
          break;
        case SensorState::kFrontLeft:
          motor_handle->SetTarget(80, Direction::kBackward, 90, Direction::kForward);
          break;
        case SensorState::kFrontRight:
          motor_handle->SetTarget(90, Direction::kForward, 80, Direction::kBackward);
          break;
        case SensorState::kLeft:
          motor_handle->SetTarget(80, Direction::kBackward, 90, Direction::kBackward);
          break;
        case SensorState::kRight:
          motor_handle->SetTarget(90, Direction::kForward, 80, Direction::kBackward);
          break;
        case SensorState::kNone:
          break;
      }
    }
  }
}
