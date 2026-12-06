#ifndef LIB_STRATEGY_RUNNER_HPP_
#define LIB_STRATEGY_RUNNER_HPP

#include "GlobalDefs.hpp"
#include "StateMachine.hpp"
#include "MotorHandler.hpp"

class StrategyRunner {
  private:
    MotorHandler *motor_handle;
    void FollowEnemy(StateMachine &state_machine);
    void SearchLeft(StateMachine &state_machine);
    void SearchRight(StateMachine &state_machine);

  public:
    StrategyRunner(MotorHandler *motor_handle);
    void RunStrategy(StateMachine &state_machine);
    void KillMotors();
};

#endif