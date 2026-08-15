#include <asio.hpp>
#include <iostream>

#include "CameraComm.h"
#include "Game.h"
#include "HostComm.h"
#include "LinearTrajectory.h"
#include "OmniKinematics.h"
#include "RobotWheelConfig.h"
#include "Timing.h"

using Clock = std::chrono::steady_clock;

RobotCommands PrepareRobotCommands(Game& soccer,
                                   const std::vector<CameraValues>& cam_vals) {
  RobotCommands robot_cmds;

  int robot_id = 0;
  for (const Robot& p : soccer.GetTeam1Players()) {
    robot_id++;
    // if (robot_id > cam_vals.size()) break;
    int cam_idx = robot_id - 1;

    RobotCommandMsg msg = robot_cmds[robot_id];

    if (cam_idx < cam_vals.size()) {
      msg.id = cam_vals[cam_idx].id;
      msg.camX = cam_vals[cam_idx].x;
      msg.camY = cam_vals[cam_idx].y;
      msg.camTheta = cam_vals[cam_idx].orientation;
    } else {
      msg.id = robot_id;
      msg.camX = 0.0f;
      msg.camY = 0.0f;
      msg.camTheta = 0.0f;
    }

    // THIS IS ABSOLUTE JUGGAR -- SUPPOSED TO BE USED TEMPORARY FOR TESTING ONLY
    auto* traj = dynamic_cast<LinearTrajectory*>(p.trajectory.get());
    LinearTrajSegments traj_segments = traj->getSegments();

    size_t nx = std::min(traj_segments.xSegs.size(), static_cast<size_t>(3));
    msg.segments_x_count = traj_segments.xSegs.size();
    for (size_t i = 0; i < nx; i++) {
      msg.segments_x[i].accel = traj_segments.xSegs[i].accel;
      msg.segments_x[i].duration = traj_segments.xSegs[i].duration;
      msg.segments_x[i].pos_start = traj_segments.xSegs[i].pos_start;
      msg.segments_x[i].vel_start = traj_segments.xSegs[i].vel_start;
    }

    size_t ny = std::min(traj_segments.ySegs.size(), static_cast<size_t>(3));
    msg.segments_y_count = ny;
    for (size_t i = 0; i < ny; i++) {
      msg.segments_y[i].accel = traj_segments.ySegs[i].accel;
      msg.segments_y[i].duration = traj_segments.ySegs[i].duration;
      msg.segments_y[i].pos_start = traj_segments.ySegs[i].pos_start;
      msg.segments_y[i].vel_start = traj_segments.ySegs[i].vel_start;
    }

    size_t nw = std::min(traj_segments.wSegs.size(), static_cast<size_t>(3));
    msg.segments_w_count = nw;
    for (size_t i = 0; i < nw; i++) {
      msg.segments_w[i].accel = traj_segments.wSegs[i].accel;
      msg.segments_w[i].duration = traj_segments.wSegs[i].duration;
      msg.segments_w[i].pos_start = traj_segments.wSegs[i].pos_start;
      msg.segments_w[i].vel_start = traj_segments.wSegs[i].vel_start;
    }
    msg.chargeVal = p.charge;
    msg.kickVal = p.kick;

    std::cout << msg.id << " " << msg.camX << " " << msg.camY << " "
              << msg.camTheta << " " << msg.chargeVal << " " << msg.kickVal
              << " ";

    for (size_t i = 0; i < msg.segments_x_count; ++i) {
      std::cout << "[X seg " << i << ": a=" << msg.segments_x[i].accel
                << " dur=" << msg.segments_x[i].duration
                << " v0=" << msg.segments_x[i].vel_start
                << " p0=" << msg.segments_x[i].pos_start << "] ";
    }

    // Print segments_y
    for (size_t i = 0; i < msg.segments_y_count; ++i) {
      std::cout << "[Y seg " << i << ": a=" << msg.segments_y[i].accel
                << " dur=" << msg.segments_y[i].duration
                << " v0=" << msg.segments_y[i].vel_start
                << " p0=" << msg.segments_y[i].pos_start << "] ";
    }

    // Print segments_w
    for (size_t i = 0; i < msg.segments_w_count; ++i) {
      std::cout << "[W seg " << i << ": a=" << msg.segments_w[i].accel
                << " dur=" << msg.segments_w[i].duration
                << " v0=" << msg.segments_w[i].vel_start
                << " p0=" << msg.segments_w[i].pos_start << "] ";
    }

    std::cout << std::endl;
  }
  return robot_cmds;
}

class Host {
 public:
  Host() {
    t_last = t_current = Clock::now();
    running = true;
  }

  void LoopStep() {
    t_current = Clock::now();
    double dt = std::chrono::duration<double>(t_current - t_last).count();
    t_last = t_current;

    std::vector<CameraValues> cam_curr_values = CameraComm::GetCameraValues();

    if (!cam_curr_values.empty()) {
      soccer.ProcessInput(dt, cam_curr_values[0].x, cam_curr_values[0].y,
                          cam_curr_values[0].orientation);
    } else {
      soccer.ProcessInput(dt, 0.0f, 0.0f, 0.0f);
    }

    soccer.ProcessInput(dt, 50, 30, 20);
    soccer.tick(dt);

    RobotCommands robot_cmds = PrepareRobotCommands(soccer, cam_curr_values);

    host_comm.SetRobotCommands(robot_cmds);

    std::this_thread::sleep_for(std::chrono::milliseconds(10));  // 100 Hz
  }

  bool Running() { return soccer.Running() && running; }

  void Exit() {
    host_comm.Exit();
    soccer.Exit();
  }

  ~Host() { Exit(); }

 private:
  Game soccer;
  HostComm host_comm;
  OmniKinematics kinematics{RobotWheelConfig::configs, MotorConstants::w_max};

  // Timing
  Clock::time_point t_current, t_last;

  bool running = false;
};

bool physical_app_running = true;

void SignalHandler(int signum) {
  std::cout << "\nSIGINT received. Shutting down...\n";
  physical_app_running = 0;
}

uint32_t HostClockFunction() {
  return std::chrono::duration_cast<std::chrono::milliseconds>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}

int main() {
  // 1. System Init
  // std::signal(SIGINT, SignalHandler);
  RegisterClock(HostClockFunction);

  // 2. Host
  Host host;

  while (host.Running() && physical_app_running) {
    host.LoopStep();
  }

  host.Exit();

  return 0;
}