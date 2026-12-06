#ifndef LIB_GLOBAL_DEFS_HPP_
#define LIB_GLOBAL_DEFS_HPP_

#define QTR1 15u
#define QTR2 16u

#define BHI_1 4u
#define BLI_1 5u
#define AHI_1 6u
#define ALI_1 7u

#define BLI_2 39u
#define BHI_2 40u
#define ALI_2 41u
#define AHI_2 42u

#define CMPR_A 0u
#define CMPR_B 0u

#define S1 14u
#define S2 13u
#define S3 12u
#define S4 11u
#define S5 10u
#define S6 9u
#define S7 3u

#define IR_PIN 2u

#define H1 17u
#define H2 18u

#define PWM_FREQ 1000
#define PWM_RES 8
#define PWM_CH1 1
#define PWM_CH2 2

#define MAX_STACK_DEPTH 10000u

#define S1_BIT (1<<0)
#define S2_BIT (1<<1)
#define S3_BIT (1<<2)
#define S4_BIT (1<<3)
#define S5_BIT (1<<4)
#define S6_BIT (1<<5)
#define S7_BIT (1<<6)

#define QTR1_BIT (1<<0)
#define QTR2_BIT (1<<1)

#define QTR_COUNT 2

#define API_URL "172.20.97.158"
#define API_PORT_STR "5000"
#define API_PORT 5000
#define MAX_HTTP_BUFFER 2048 

enum class RobotTask : unsigned char {
  kRunMatches = 0x42, 
  kSendData
};

enum class FightState : unsigned char {
  kStandby = 0x0,
  kFighting,
  kStop
};

enum class Strategy : unsigned char {
  kSearchLeft = 0x3,
  kSearchRight,
  kFollowEnemy,
};

enum class SensorState : unsigned char {
  kLeft,
  kFrontLeft,
  kFront,
  kFrontRight,
  kRight,
  kNone
};

enum class QTRState : unsigned char {
  kLeft,
  kRight,
  kBoth,
  kNone
};

enum class MotorSpeeds : unsigned char {
  kReverseFast,
  kReverseSlow,
  kStopped,
  kForwardSlow,
  kForwardFast,
  kLeftSlow,
  kLeftFast,
  kRightSlow,
  kRightFast
};

struct States {
  RobotTask robot_task {RobotTask::kRunMatches};
  FightState fight_state {FightState::kStandby};
  Strategy strategy {Strategy::kSearchLeft};
  SensorState sensor_state {SensorState::kNone};
  QTRState qtr_state {QTRState::kNone};
};
#endif