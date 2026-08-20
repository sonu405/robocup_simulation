#include "CameraComm.h"
#include "Game.h"
#include "HostComm.h"
#include "OmniKinematics.h"
#include "RobotWheelConfig.h"
#include "Timing.h"

class Host {
 public:
  static uint32_t HostClockFunction();

  Host();
  void LoopStep();

  bool Running();
  void Exit();
  ~Host();

 private:
  Game soccer;
  HostComm host_comm;
  OmniKinematics kinematics{RobotWheelConfig::configs, MotorConstants::w_max};

  // Timing
  Clock::time_point t_current, t_last;

  bool running = false;
};