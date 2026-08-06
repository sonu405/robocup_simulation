#pragma once

#include <random>
#include <vector>

#include "Ball.h"
#include "Robot.h"
#include "glm/glm.hpp"

/*
A pass has following attributes;
- source
- target
- kick type: chip or straight
- duration: time from source to target
- kick_speed: initial ball velocity at source.
- receiving speed: ball velocity at target
- receiving mode: ball receivied and stopped at target or immediately
redirected.
- preparation time: time that will pass before ball will be kicked.
- Shooting robot:
- receiving robot

Note: kick_speed, duration and receiving speed would be based on the Two Phase
ball model.


To create such pass, we need the two inputs
- desired receiving ball speed: constant speed for the receiving speed when
creating a pass. Tigers set to 3m/s.
- minimum pass duration: how long should the pass take at minimum, including the
preparation time.





Before 1st phase, we must calculate a circle each candidate robot can go in the
time duration of the pass.


1st Phase: Pass Generation
We look for pass targets for individual robots are reachable by the robot within
a certain time horizon.







*/
using glm::vec2;
struct Pass {
  vec2 source;              // position at which ball is kicked
  vec2 target;              // position where ball is received
  double duration;          // time from source to target
  double kick_speed;        // initial ball velocity at source.
  double receiving_speed;   // ball velocity at target
  double preparation_time;  // time that will pass before ball will be kicked.
  Robot* shooting_robot;
  Robot* receiving_robot;

  // - kick type: chip or straight -- currently only straight
  // - receiving mode: ball receivied and stopped at target or immediately
  // redirected.
};

using std::vector;

class PassStrategy {
  std::mt19937& gen;

  vec2 sampleInCircle(const Robot::ReachablityCircle circle);

 public:
  PassStrategy(std::mt19937& gen) : gen(gen) {}

  vector<Pass> generateCandidatePasses(Robot& shooter, Robot& receiver, Ball* ball, int num_samples = 5);
};
