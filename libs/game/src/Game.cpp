#include "Game.h"
#include <complex.h>

#include <algorithm>
#include <cstdlib>
#include <iostream>
#include <memory>
#include <random>
#include <vector>

#include "BallTrajectory.h"
#include "Event.h"
#include "GameObject.h"
#include "ITrajectory.h"
#include "LineRenderer.h"
#include "LinearTrajectory.h"
#include "Robot.h"
#include "SpliceTrajectory.h"
#include "SystemConstants.h"
#include "TrajectoryObstacle.h"
#include "Window.h"
#include "glm/detail/func_geometric.hpp"
#include "glm/detail/func_trigonometric.hpp"
#include "glm/detail/type_vec.hpp"

#ifndef SHADER_DIR
#define SHADER_DIR ""
#endif

#ifndef TEXTURE_DIR
#define TEXTURE_DIR ""
#endif

#ifndef LEVEL_DIR
#define LEVEL_DIR ""
#endif

#include "GameConfig.h"
#include "FieldCoordinates.h"
#include "RRTX.h"
#include "SystemCoordinates.h"
#include "TrajectoryObstacle.h"

using glm::vec2;
using std::cout;
using std::endl;
using std::make_unique;
using std::unique_ptr;
using std::vector;

Game::Game()
    : state(GAME_ACTIVE),
      game_window(SystemConstants::screen_width, SystemConstants::screen_height,
                  "Soccer Simulator") {
  std::cout << "          KEYBOARD CONTROLS             " << std::endl;
  std::cout << "  [J] - Toggle Algorithm Debug Logs     " << std::endl;
  std::cout << "  [M] - Toggle Motion Physics Logs      " << std::endl;
  std::cout << "  [N] - Toggle Strategy Logs            " << std::endl;
  std::cout << "  [K] - Kick Ball                       " << std::endl;
  std::cout << "  [L] - Toggle Auto / Manual Mode       " << std::endl;
  resource_manager.LoadShader(SHADER_DIR "sprite.vs", SHADER_DIR "sprite.fs",
                              nullptr, "sprite");
  resource_manager.LoadShader(SHADER_DIR "line.vs", SHADER_DIR "line.fs",
                              nullptr, "line_renderer");
  glm::mat4 projection = glm::ortho(
      0.0f, static_cast<float>(SystemConstants::screen_width),
      static_cast<float>(SystemConstants::screen_height), 0.0f, -1.0f, 1.0f);

  resource_manager.GetShader("sprite").Use().SetInteger("image", 0);
  resource_manager.GetShader("sprite").SetMatrix4("projection", projection);

  resource_manager.GetShader("line_renderer").Use();
  resource_manager.GetShader("line_renderer")
      .SetMatrix4("projection", projection);

  resource_manager.LoadTexture(TEXTURE_DIR "background.jpg", false,
                               "background");
  resource_manager.LoadTexture(TEXTURE_DIR "awesomeface.png", true, "face");
  resource_manager.LoadTexture(TEXTURE_DIR "robot.png", true, "robot");

  ObjectPosInit();  // initiliase players and ball positions

  static Shader shader = resource_manager.GetShader("sprite");
  renderer = new SpriteRenderer(shader);

  static Shader line_shader = resource_manager.GetShader("line_renderer");
  line_renderer = new LineRenderer(line_shader);

  // Subscribe Game to events
  auto bus = game_window.Bus();

  m_KeyPressedConn = bus->Subscribe<KeyPressedEvent>(
      [this](const KeyPressedEvent& e) { OnKeyPressed(e); });
  m_KeyReleasedConn = bus->Subscribe<KeyReleasedEvent>(
      [this](const KeyReleasedEvent& e) { OnKeyReleased(e); });
}

void Game::Exit() {
  Cleanup();
  resource_manager.Clear();

  glfwTerminate();
}

Game::~Game() { Exit(); }

bool Game::Running() { return !glfwWindowShouldClose(game_window.m_Window); }

void Game::Cleanup() {
  if (renderer == nullptr) return;
  std::cout << "[INFO] [Game]: Shutting down and cleaning up memory..."
            << std::endl;
  delete renderer;
  renderer = nullptr;

  for (GameObject* p : team1_players) delete p;
  team1_players.clear();

  for (GameObject* p : team2_players) delete p;
  team2_players.clear();

  delete ball;
  ball = nullptr;
}

void Game::ObjectPosInit() {
  // Team 1 players — positions defined in meters then converted to pixels.
  // Meter origin is the top-left of the screen (same as pixel origin).
  // Field outer boundary: FIELD_OUTER_WIDTH_M x FIELD_OUTER_HEIGHT_M.
  const float W = FieldCoordinates::FIELD_OUTER_WIDTH_M;
  const float H = FieldCoordinates::FIELD_OUTER_HEIGHT_M;
  const float r = GameConfig::player_radius;  // meters

  // Helper: convert a (fraction_of_field_x, fraction_of_field_y) position
  // in meter-space to pixel-space, offset by robot radius so sprite is centred.
  auto mpos = [&](float fx, float fy) -> vec2 {
    return FieldCoordinates::metersToPixels(fx * W, fy * H - r);
  };

  std::vector<vec2> player_positions;
  player_positions.push_back(mpos(0.4f, 0.2f));
  player_positions.push_back(mpos(0.7f, 0.3f));
  player_positions.push_back(mpos(0.6f, 0.4f));
  player_positions.push_back(mpos(0.5f, 0.5f));
  player_positions.push_back(mpos(0.3f, 0.7f));
  player_positions.push_back(mpos(0.7f, 0.2f));
  player_positions.push_back(mpos(0.95f, 0.9f));
  player_positions.push_back(mpos(0.1f, 0.05f));


  // Player radius and velocity must be converted to pixels for the renderer
  // and for the pixel-space trajectory system.
  const float r_px  = FieldCoordinates::radiusToPixels(GameConfig::player_radius);
  const float v_px  = GameConfig::player_velocity * FieldCoordinates::PPM_X;  // px/s

  for (int i = 0; i < (int)player_positions.size(); i++) {
    Robot* p = new Robot(
        sim_clock, player_positions[i], r_px,
        vec2(0.0f, 0.0f), // initialized stationary
        resource_manager.GetTexture("robot"), false);
    team1_players.push_back(p);
  }

  // Ball — spawn just ahead of first robot
  const float ball_r_px = FieldCoordinates::radiusToPixels(GameConfig::ball_radius);
  vec2 ballPos = player_positions[0] +
                 vec2(r_px * 2.0f + FieldCoordinates::metersToPixelsX(0.005f),
                      r_px - ball_r_px);

  const float ball_v_px = GameConfig::initial_ball_velocity.first * FieldCoordinates::PPM_X;
  ball = new Ball(sim_clock, ballPos, ball_r_px,
                  vec2(ball_v_px, ball_v_px),
                  resource_manager.GetTexture("face"), true);
  ball->trajectory = std::make_unique<BallTrajectory>(BallTrajectory(
      sim_clock, 0, ball->position, vec2(1.0f, 1.0f), ball->radius));
}

void Game::UpdateSimulation(double dt) {
  sim_clock += dt;
  // HandleManualKick();

  HandleBallMotion(dt);  // For testing right now

  // ball->Move(dt, SystemConstants::screen_width,
  // SystemConstants::screen_height);

  // GameObject* movableBot = nullptr;
  // for (GameObject* p : team1_players)
  //   if (!p->lock) movableBot = p;
  // for (GameObject* p : team2_players)
  //   if (!p->lock) movableBot = p;

  // This generates trajectories for robot movement
  UpdateRandomRobotMovement(dt);



  for (auto* robot : team1_players) {
    UpdateManualMotion(robot, dt);
  }

#warning handle the collisions correctly; the previous collision handling sucks for the curent logic.
  // this->DoCollisions();

  glClearColor(0.0f, 0.0f, 0.0f, 1.0f);
  glClear(GL_COLOR_BUFFER_BIT);

  Render();
  glfwSwapBuffers(game_window.m_Window);
}

void Game::Update(double dt) { UpdateSimulation(dt); }

void Game::ProcessInput(double dt, double posX, double posY, double theta) {
  glfwPollEvents();

  ProcessMouseClickMovement();

  for (Robot* p : team1_players) ProcessPlayerInput(p, dt, posX, posY, theta);
  for (Robot* p : team2_players) ProcessPlayerInput(p, dt, posX, posY, theta);
}

void Game::Render() {
  if (this->state == GAME_ACTIVE) {
    static Texture2D texture = resource_manager.GetTexture("background");
    renderer->DrawSprite(
        texture, vec2(0.0f, 0.0f),
        vec2(SystemConstants::screen_width, SystemConstants::screen_height),
        0.0f);
    // this->Levels[this->level].Draw(*renderer);

    for (GameObject* p : team1_players) {
      vec2 target = p->trajectory->getEnd() + p->size * 0.5f;
      line_renderer->DrawLine(p->GetCenter(), target,
                              glm::vec3(0.0f, 1.0f, 0.0f));
      p->Draw(*renderer);
    }

    for (GameObject* p : team2_players) p->Draw(*renderer);

    ball->Draw(*renderer);
  }
}

Direction VectorDirection(vec2 target) {
  vec2 compass[] = {
      vec2(0.0f, 1.0f),   // up
      vec2(1.0f, 0.0f),   // right
      vec2(0.0f, -1.0f),  // down
      vec2(-1.0f, 0.0f)   // left
  };
  float max = 0.0f;
  unsigned int best_match = -1;
  for (unsigned int i = 0; i < 4; i++) {
    float dot_product = glm::dot(glm::normalize(target), compass[i]);
    if (dot_product > max) {
      max = dot_product;
      best_match = i;
    }
  }
  return (Direction)best_match;
}

Collision CheckCollision(GameObject& one,
                         GameObject& two)  // Circle - Circle collision
{
  vec2 centerOne(one.position + one.radius);
  vec2 centerTwo(two.position + two.radius);
  vec2 difference = centerOne - centerTwo;
  float distance = glm::length(difference);
  float radiiSum = one.radius + two.radius;

  if (distance <= radiiSum) {
    vec2 face_dir(cos(glm::radians(two.rotation)),
                  sin(glm::radians(two.rotation)));
    float projected_dist = glm::dot(difference, face_dir);
    if (projected_dist >= radiiSum - FieldCoordinates::metersToPixelsX(GameConfig::stuck_error)) {

      if (one.owner == nullptr) {
        one.owner = &two;
      }
    }
    return std::make_tuple(true, VectorDirection(difference), difference);
  }

  else
    return std::make_tuple(false, UP, vec2(0.0f, 0.0f));
}

void Game::DoCollisions() {
  std::vector<GameObject*> all_players;
  all_players.insert(all_players.end(), team1_players.begin(),
                     team1_players.end());
  all_players.insert(all_players.end(), team2_players.begin(),
                     team2_players.end());

  for (size_t i = 0; i < all_players.size(); i++) {
    for (size_t j = i + 1; j < all_players.size(); j++) {
      HandleBotCollision(all_players[i], all_players[j]);
    }
  }

#warning make new trajectories on collision instead of the current logic.
  for (GameObject* p : team1_players) HandleBallCollision(p);
  for (GameObject* p : team2_players) HandleBallCollision(p);
}

const std::vector<Robot*>& Game::GetTeam1Players() const {
  return team1_players;
}

void Game::HandleManualKick() {
  // kick signal is set/cleared by ProcessInput (K=1.0f, P=0.0f) and persists
  // across frames — PrepareRobotCommands reads it from p->kick each cycle.

  // if (keys[GLFW_KEY_K] && ball->owner != nullptr) {
  //   vec2 face_dir(cos(glm::radians(ball->owner->rotation)),
  //                 sin(glm::radians(ball->owner->rotation)));
  //   ball->velocity = face_dir * 500.0f;
  //   ball->owner = nullptr;
  // }

  // cout << "faceDir: (x,y): (" << team1_players[0]->getFaceDir().x << ","
  //      << team1_players[0]->getFaceDir().y << ")" << endl;

  if (keys[GLFW_KEY_K] && !keys_processed[GLFW_KEY_K]) {
    keys_processed[GLFW_KEY_K] = true;
    std::cout << "K KEY PRESSED FOR KICK\r\n";

    // find robot which is grabbing the ball
    int i;
    for (i = 0; i < team1_players.size(); i++) {
      if (team1_players[i]->getState() == RobotState::GrabbingBall) {
        break;
      }
    }

    if (i == team1_players.size()) {
      std::cout << "No robot currently has the ball — ignoring kick\r\n";
      return;
    }

    vec2 kick_dir = team1_players[i]->getFaceDir();

    ball->trajectory = std::make_unique<BallTrajectory>(
        BallTrajectory(sim_clock,
                       5.0f * FieldCoordinates::PPM_X,  // 5 m/s kick speed → px/s
                       ball->position, kick_dir, ball->radius));

  }
}

void Game::UpdateManualMotion(GameObject* robot, double dt) {
#warning : Check if the velocities are in world frame or local frame;

  robot->velocity = robot->trajectory->velocityAt(sim_clock);
  robot->ang_vel = robot->trajectory->angVelocityAt(sim_clock);

  robot->position += (float)dt * robot->velocity;
  robot->rotation += robot->ang_vel * dt;

  // Hard clamp to keep robot within field borders
  const float bx = FieldCoordinates::BORDER_X_PX;
  const float by = FieldCoordinates::BORDER_Y_PX;
  robot->position.x = std::clamp(robot->position.x, bx,
                                 static_cast<float>(SystemConstants::screen_width) - bx);
  robot->position.y = std::clamp(robot->position.y, by,
                                 static_cast<float>(SystemConstants::screen_height) - by);
}



void Game::ProcessPlayerInput(GameObject* Player, double dt, double posX,
                              double posY, double theta) {
  vec2 oldPosition = Player->position;

  bool isStuckToThisPlayer = ball->owner == Player;
  if (!Player->lock) {
    if (this->state == GAME_ACTIVE) {
      float velocity = GameConfig::player_velocity * FieldCoordinates::PPM_X * dt;  // px/frame

      if (keys[GLFW_KEY_P]) {
        passive = true;
      } else if (keys[GLFW_KEY_O]) {
        passive = false;
      }

      if (passive) {
        // Camera delivers positions in mm relative to field centre.
        // Inner play area: 3570 mm wide (X), 2380 mm tall (Y).
        // Convert mm → meters, then apply border offset, then → pixels.
        //
        // Camera range: posX ∈ [-1785, +1785] mm  →  field X [0, 3570] mm
        //               posY ∈ [-1190, +1190] mm  →  field Y [0, 2380] mm  (Y axis flipped)
        const float cam_x_m = (posX / 1000.0f) + FieldCoordinates::FIELD_INNER_WIDTH_M  / 2.0f
                              + FieldCoordinates::BORDER_X_M;  // [0, FIELD_OUTER_WIDTH_M]
        const float cam_y_m = (-posY / 1000.0f) + FieldCoordinates::FIELD_INNER_HEIGHT_M / 2.0f
                              + FieldCoordinates::BORDER_Y_M;  // [0, FIELD_OUTER_HEIGHT_M]
        vec2 cam_px = FieldCoordinates::metersToPixels(cam_x_m, cam_y_m);
        Player->position.x = cam_px.x;
        Player->position.y = cam_px.y;
        Player->rotation = theta * 180.0f / 3.14159f;
        if (isKeyDown(GLFW_KEY_C)) {
          Player->charge = 1.0f;
        }
        if (keys[GLFW_KEY_V]) {
          Player->charge = 0.0f;
        }
        if (keys[GLFW_KEY_K]) {
          Player->kick = 1.0f;
        }
        if (keys[GLFW_KEY_I]) {
          Player->kick = 0.0f;
        }
      }

      else {
        // Keyboard boundary clamping uses pixel-converted field borders
        const float bx = FieldCoordinates::BORDER_X_PX;  // left/right border in px
        const float by = FieldCoordinates::BORDER_Y_PX;  // top/bottom border in px
        if (keys[GLFW_KEY_A]) {
          if (Player->position.x >= bx) {
            Player->position.x -= velocity;
            if (isStuckToThisPlayer) ball->position.x -= velocity;
          }
        }
        if (keys[GLFW_KEY_D]) {
          if (Player->position.x <=
              SystemConstants::screen_width - Player->size.x - bx) {
            Player->position.x += velocity;
            if (isStuckToThisPlayer) ball->position.x += velocity;
          }
        }

        if (keys[GLFW_KEY_W]) {
          if (Player->position.y >= by) {
            Player->position.y -= velocity;
            if (isStuckToThisPlayer) ball->position.y -= velocity;
          }
        }
        if (keys[GLFW_KEY_S]) {
          if (Player->position.y <=
              SystemConstants::screen_height - Player->size.y - by) {
            Player->position.y += velocity;
            if (isStuckToThisPlayer) ball->position.y += velocity;
          }
        }
        if (keys[GLFW_KEY_C]) {
          Player->charge = 1.0f;
        }
        if (keys[GLFW_KEY_V]) {
          Player->charge = 0.0f;
        }
        if (keys[GLFW_KEY_K]) {
          Player->kick = 1.0f;
        }
        if (keys[GLFW_KEY_I]) {
          Player->kick = 0.0f;
        }

        // std::cout << "Player Position: (" << Player->position.x << ", " <<
        // Player->position.y
        // << ")" << std::endl;

        float rotation_velocity = GameConfig::player_rotation_velocity * dt;
        float rot_change = 0.0f;
        if (keys[GLFW_KEY_Q]) {
          rot_change -= rotation_velocity;
        }
        if (keys[GLFW_KEY_E]) {
          rot_change += rotation_velocity;
        }

        if (rot_change != 0.0f) {
          Player->rotation += rot_change;
          Player->rotation = std::fmod(Player->rotation, 360.0f);
          if (Player->rotation < 0.0f) Player->rotation += 360.0f;
          if (isStuckToThisPlayer) {
            vec2 player_center = Player->position + Player->radius;
            vec2 ball_center = ball->position + ball->radius;
            vec2 diff = ball_center - player_center;

            float angle = glm::radians(rot_change);
            float cos_a = cos(angle);
            float sin_a = sin(angle);

            vec2 new_diff(diff.x * cos_a - diff.y * sin_a,
                          diff.x * sin_a + diff.y * cos_a);

            ball->position = player_center + new_diff - ball->radius;
          }
        }
      }
    }
  } else if (!team2_players.empty() && Player == team2_players[0]) {
    if (this->state == GAME_ACTIVE) {
      float velocity = GameConfig::player_velocity * FieldCoordinates::PPM_X * dt;  // px/frame
      const float bx = FieldCoordinates::BORDER_X_PX;
      const float by = FieldCoordinates::BORDER_Y_PX;
      if (keys[GLFW_KEY_LEFT]) {
        if (Player->position.x >= bx) {
          Player->position.x -= velocity;
          if (isStuckToThisPlayer) ball->position.x -= velocity;
        }
      }
      if (keys[GLFW_KEY_RIGHT]) {
        if (Player->position.x <=
            SystemConstants::screen_width - Player->size.x - bx) {
          Player->position.x += velocity;
          if (isStuckToThisPlayer) ball->position.x += velocity;
        }
      }

      if (keys[GLFW_KEY_UP]) {
        if (Player->position.y >= by) {
          Player->position.y -= velocity;
          if (isStuckToThisPlayer) ball->position.y -= velocity;
        }
      }
      if (keys[GLFW_KEY_DOWN]) {
        if (Player->position.y <=
            SystemConstants::screen_height - Player->size.y - by) {
          Player->position.y += velocity;
          if (isStuckToThisPlayer) ball->position.y += velocity;
        }
      }
    }
  }

  if (dt > 0.0001) {
    // Velocity is in pixels/second here; PhysicalApp converts to m/s via
    // FieldCoordinates::pixelsToMeters() before radio transmission.
    Player->velocity =
        (Player->position - oldPosition) / static_cast<float>(dt);
  } else {
    Player->velocity = vec2(0.0f, 0.0f);
  }
}

void Game::ProcessMouseClickMovement() {
  // printing coordinates of the field where the mouse clicks
  if (glfwGetMouseButton(this->game_window.m_Window, GLFW_MOUSE_BUTTON_LEFT) ==
      GLFW_PRESS) {
    double xpos, ypos;
    glfwGetCursorPos(this->game_window.m_Window, &xpos, &ypos);

    std::cout << "Mouse clicked at: (" << xpos << ", " << ypos << ")\n";
  }

  /*
  Handling the case when the mouse clicks in the manual mode, we use our custom
  bang bang profiler to move there.
  */
  static bool prevLeftClick = false;
  bool leftClick = glfwGetMouseButton(this->game_window.m_Window,
                                      GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS;
  if (!prevLeftClick && leftClick) {
    double xpos, ypos;
    glfwGetCursorPos(this->game_window.m_Window, &xpos, &ypos);

    Robot* robot = team1_players[0];

    // robot->trajectory = std::make_unique<LinearTrajectory>(
    //     LinearTrajectory(sim_clock, robot->position, vec2(xpos, ypos),
    //                      robot->rotation, robot->velocity, robot->ang_vel,
    //                      robot->rotation));
    std::cout << "robot->current_rotation: " << robot->rotation
              << "\r\n target rotation: " << robot->getTargetRotation()
              << "\r\n";
    robot->setTargetRotation(robot->rotation + glm::radians(270.0));
  }

  prevLeftClick = leftClick;
}

void Game::HandleBallCollision(GameObject* player) {
  Collision result = CheckCollision(*ball, *player);
  if (std::get<0>(result)) {
    vec2 diff = std::get<2>(result);
    float dist = glm::length(diff);
    float penetration = (ball->radius + player->radius) - dist;
    if (dist > 0.0f && penetration > 0.0f) {
      ball->position += glm::normalize(diff) * penetration;
    }

    if (ball->owner == nullptr) {
      if (glm::length(ball->velocity) > 0.0f && dist > 0.0f) {
        vec2 normal = glm::normalize(diff);
        float velocityDotNormal = glm::dot(ball->velocity, normal);

        if (velocityDotNormal < 0.0f) {
          ball->velocity = ball->velocity - 2.0f * velocityDotNormal * normal;
          // ball->velocity *= GameConfig::ball_restitution;
        }
      }
    }
  }
}

void Game::HandleBotCollision(GameObject* p1, GameObject* p2) {
  if (p1 == p2) return;
  vec2 c1 = p1->position + p1->radius;
  vec2 c2 = p2->position + p2->radius;
  vec2 diff = c1 - c2;
  float dist = glm::length(diff);
  float radiiSum = p1->radius + p2->radius;
  if (dist < radiiSum && dist > 0.0f) {
    float penetration = radiiSum - dist;
    vec2 normal = glm::normalize(diff);
    if (!p1->lock && p2->lock) {
      p1->position += normal * penetration;
    } else if (p1->lock && !p2->lock) {
      p2->position -= normal * penetration;
    } else if (!p1->lock && !p2->lock) {
      p1->position += normal * (penetration / 2.0f);
      p2->position -= normal * (penetration / 2.0f);
    }
  }
}

void Game::UpdateRandomRobotMovement(double dt) {
  // // we generate the straight line trajectory for each of the robot.
  // // this->generateRandomTrajectoriesForRobots(dt);
  // this->MoveRobotToBall_testing();

  assignRobotRoles();

  for (int i = 0; i < team1_players.size(); i++) {
    Robot* robot = team1_players[i];

    // Generate the linear trajectory every 100ms or target changed (TODO
    // later).
    if (sim_clock - robot->getLastReplanTime() < 0.1) {
      continue;
    }
    robot->setLastReplanTime(sim_clock);

    // This switch case is responsible for setting up the targets for the
    // trajectories that would be generated by the generateRobotTrajectory
    // fucntion after accouting for collisions.

    switch (robot->getState()) {
      case RobotState::ApproachingStationaryBall: {
        // Making robot face the ball.
        vec2 face_dir = glm::normalize(ball->position - robot->position);
        robot->setTargetRotation(atan2(face_dir.y, face_dir.x));

        vec2 target = ball->position;
        vec2 dir = glm::normalize(target - robot->position);
        float offset = ball->radius + robot->radius;

        robot->setTarget(target - offset * dir);
        if (glm::length(robot->position - ball->position) <= offset) {
          cout << "ApproachingStationaryBall ---> GrabbingBall" << endl;
          robot->setState(RobotState::GrabbingBall);

          ball->is_held = true;
          ball->ball_holder = robot;
        }
      } break;

      case RobotState::ReceivingBall: {
        // Making robot face the ball.
        vec2 face_dir = glm::normalize(ball->position - robot->position);
        robot->setTargetRotation(atan2(face_dir.y, face_dir.x));

        // Find the robot time to ball
        optional<double> time = robot->timeToInterceptBall(ball);
        if (!time) {
          #warning If the ball is outside the field (case of !time), why set to IDLE? 
          robot->setState(RobotState::Idle);   // don't get stuck — let assignRobotRoles retry next tick
          break;  // ball is outside the court so can't be intercepted
        }

        // note that the timeToInterceptBall has already ensured at this point
        // that (specifically) linear trajectory that we may make at this point
        // would be able to reach in time to the ball. It returns us the time in
        // ball's trajectory where the interception can occur.

        robot->setTarget(
            ball->trajectory->positionAt(sim_clock + time.value()));

        double ball_dist = glm::length(robot->position - ball->position);
        double offset = ball->radius + robot->radius;
        if (ball_dist <= offset) {
          ball->is_held = true;
          ball->ball_holder = robot;

          robot->setState(RobotState::GrabbingBall);
        }
      } break;

      case RobotState::GrabbingBall: {
        // kick in a random direction;
        cout << "Someone is grabbing the ball: " << endl;

        if (sim_clock - robot->last_kick_time < 2) break;
        robot->last_kick_time = sim_clock;

        vec2 kick_dir;
        if (team1_players.size() > 1) {
          // Pick a random teammate to pass to (instead of always the farthest one in the corner)
          static std::random_device rd;
          static std::mt19937 gen(rd());
          std::uniform_int_distribution<> distrib(0, team1_players.size() - 1);
          
          int ind;
          do {
            ind = distrib(gen);
          } while (team1_players[ind] == robot);

          kick_dir = glm::normalize(team1_players[ind]->position - robot->position);
        } else {
          // No other players to pass to, just kick towards the center of the field
          vec2 center_pos(SystemConstants::screen_width / 2.0f, SystemConstants::screen_height / 2.0f);
          kick_dir = glm::normalize(center_pos - robot->position);
          if (std::isnan(kick_dir.x)) kick_dir = vec2(1.0f, 0.0f); // Fallback
        }

        ball->is_held = false;
        ball->ball_holder = nullptr;

        ball->trajectory = std::make_unique<BallTrajectory>(BallTrajectory(
            sim_clock,
            2.5f * FieldCoordinates::PPM_X,  // Decreased kick speed: 2.5 m/s → px/s
            ball->position, kick_dir, ball->radius));


        robot->setState(RobotState::Idle);
      } break;

      case RobotState::Idle: {
        vec2 repulsion(0.0f, 0.0f);

        // From ball  (distances in pixels, clearance constants converted from meters)
        vec2 to_robot = robot->position - ball->position;
        double dist_to_ball = glm::length(to_robot);
        const float min_ball_px   = FieldCoordinates::metersToPixelsX(GameConfig::MIN_BALL_CLEARANCE);
        const float min_robot_px  = FieldCoordinates::metersToPixelsX(GameConfig::MIN_ROBOT_CLEARANCE);

        if (dist_to_ball < min_ball_px &&
            dist_to_ball > 1e-3f) {
          float strength = (min_ball_px - dist_to_ball);
          repulsion += glm::normalize(to_robot) * strength;
        }

        // repulsion from other robots
        for (Robot* other : team1_players) {
          if (other == robot) continue;

          vec2 dist = robot->position - other->position;
          float d = glm::length(dist);
          if (d < min_robot_px && d > 1e-3f) {
            float strength = (min_robot_px - d);
            repulsion += glm::normalize(dist) * strength;
          }
        }

        if (glm::length(repulsion) > 1e-3f) {
          vec2 desired =
              robot->position +
              glm::normalize(repulsion) *
                  FieldCoordinates::metersToPixelsX(GameConfig::CLEARANCE_STEP_SIZE);  // m→px


          // clamp to field bounds so it doesn't try to leave the playable area
          const float bx = FieldCoordinates::BORDER_X_PX;
          const float by = FieldCoordinates::BORDER_Y_PX;
          desired.x = std::clamp(desired.x, bx,
                                 static_cast<float>(SystemConstants::screen_width) - bx);
          desired.y = std::clamp(desired.y, by,
                                 static_cast<float>(SystemConstants::screen_height) - by);

          robot->setTarget(desired);
        } else {
          robot->setTarget(robot->position);
        }
      } break;
    }

    generateRobotTrajectory(robot);
  }
}

void Game::generateRandomTrajectoriesForRobots(double dt) {
  static double accumulate_dt;
  accumulate_dt += dt;

  // We update the target positon of each robot randomly every 2s
  if (accumulate_dt < 5.0f) {
    return;
  }

  accumulate_dt -= 5.0f;

  // For random coordinates
  static std::random_device rd;
  static std::mt19937 gen(rd());

  std::uniform_real_distribution<double> xpos_gen(
      0, SystemConstants::screen_width - 50);
  std::uniform_real_distribution<double> ypos_gen(
      0, SystemConstants::screen_height - 50);

  for (Robot* robot : team1_players) {
    vec2 target = vec2(xpos_gen(gen), ypos_gen(gen));

    robot->setTarget(target);

    // robot->trajectory = std::make_unique<LinearTrajectory>(
    //     LinearTrajectory(sim_clock, robot->position, robot->getTarget(),
    //                      robot->rotation, robot->velocity, robot->ang_vel));
  }
}

bool Game::isCollisionOnTrajectory(GameObject* robot, IObstacle* obstacle) {
  // robot_max_velocity is in m/s; convert to px/s for pixel-space trajectory math
  float robot_max_speed =
      static_cast<float>(GameConfig::robot_max_velocity) * FieldCoordinates::PPM_X;

  /*
  Since we're supposed to replan every say 10ms so therefore, we should not care
  about care collisions which occur very far in the future on the robots
  trajectory, thus, we limit to how much in future we are about the collision by
  tuning REPLAN_HORIZON.

  Note: REPLAN_HORIZON comes at rick so tune very cautiously.
  */
  double acc_time = sim_clock;
  double end_time = sim_clock + robot->trajectory->totalTime();
  // double end_time = std::min(sim_clock + robot->trajectory->totalTime(), sim_clock + GameConfig::REPLAN_HORIZON);

  while (acc_time < end_time) {
    /*
    First, we need to determine the extra margin that is how much extra
    space/distance we must keep between the obstracle's boudary and our
    robot. Its calculated based on our speed (say of Robot 1) as

    m = (min(v_max, v_t) / v_max)^2 * m_base
    */
    vec2 currRobotVel = robot->trajectory->velocityAt(acc_time);
    vec2 robotPos = robot->trajectory->positionAt(acc_time);

    double dist_margin = (std::min(robot_max_speed, glm::length(currRobotVel)) /
                          robot_max_speed);

    dist_margin = dist_margin * dist_margin *
                  FieldCoordinates::metersToPixelsX(GameConfig::robot_distance_margin);


    /*
    Now, we calculate the distance from other robots using
    | mag(robot_pos, target_pos) |
    */
    double raw_dist = obstacle->distanceAt(acc_time, robotPos);
    double clearance =
        raw_dist - dist_margin - (robot->radius + obstacle->getRadius());

    if (clearance < 0.0) {
      // DEBUG
      std::cout << "COLLISION predicted: t=" << acc_time
                << " raw_dist=" << raw_dist << " margin=" << dist_margin
                << " radiiSum=" << (robot->radius + obstacle->getRadius())
                << " clearance=" << clearance << "\n";
      return true;
    }

    // Time_step after which we must look for collision in the obstacle
    // robots trajectory Minimum time step: 0.05s = 50ms and max time step =
    // 0.2s = 200ms
    double time_step = std::clamp(clearance / robot_max_speed, 0.05, 0.2);
    acc_time += time_step;
  }
  return false;
}

void Game::HandleBallMotion(double dt) {
  if (ball->is_held) {
    vec2 face_dir = ball->ball_holder->getFaceDir();
    ball->position = ball->ball_holder->position -
                     face_dir * (ball->ball_holder->radius + ball->radius);
    ball->velocity = vec2(0, 0);
    return;
  }

  ball->velocity = ball->trajectory->velocityAt(sim_clock);
  ball->ang_vel = ball->trajectory->angVelocityAt(sim_clock);

  ball->position += (float)dt * ball->velocity;

  // Clamp ball to inner play area using calibrated border offsets
  const float bx = FieldCoordinates::BORDER_X_PX;
  const float by = FieldCoordinates::BORDER_Y_PX;
  if (ball->position.x >= (SystemConstants::screen_width - bx))
    ball->position.x = SystemConstants::screen_width - bx;
  else if (ball->position.x < bx)
    ball->position.x = bx;

  if (ball->position.y >= (SystemConstants::screen_height - by))
    ball->position.y = SystemConstants::screen_height - by;
  else if (ball->position.y < by)
    ball->position.y = by;

  ball->rotation += glm::degrees(ball->ang_vel * dt);
}

void Game::MoveRobotToBall_testing() {
  for (Robot* robot : team1_players) {
    // Making robot face the ball.
    vec2 target = ball->position;
    vec2 dir = glm::normalize(target - robot->position);
    float offset = ball->radius + robot->radius;
    robot->setTargetRotation(atan2(dir.y, dir.x));

    // robot->setTarget(target - offset * dir);
    // robot->setState(RobotState::ReceivingBall);

    // Now, when the kick happens, the
  }
}

void Game::generateRobotTrajectory(Robot* robot) {
  vec2 initial_vel = robot->trajectory->velocityAt(sim_clock);
  double initial_ang_vel = robot->trajectory->angVelocityAt(sim_clock);

  robot->trajectory = std::make_unique<LinearTrajectory>(LinearTrajectory(
      sim_clock, robot->position, robot->getTarget(), robot->rotation,
      initial_vel, initial_ang_vel, robot->getTargetRotation()));

  // Look for collision of say robot 1 with every obstacle at dynamic steps
  vector<unique_ptr<IObstacle>> traj_obstacles;

  // push boundary and penalty area as obstacle
  // traj_obstacles.push_back(
  //     make_unique<RectangleObstacle>(vec2(35, 41), vec2(595, 625), true));

  // Make the obstacle list
  if (robot->getState() == RobotState::Supporter ||
      robot->getState() == RobotState::Idle) {
    traj_obstacles.push_back(
        make_unique<TrajectoryObstacle>(ball->trajectory.get(), ball->radius));
  }

  for (GameObject* obstacle_robot : team1_players) {
    if (robot != obstacle_robot) {
      traj_obstacles.push_back(make_unique<TrajectoryObstacle>(
          obstacle_robot->trajectory.get(), obstacle_robot->radius));
    }
  }

  // Check for collisions of the above straight line linear trajectories
  bool collision = false;
  for (auto& obstacle : traj_obstacles) {
    if (isCollisionOnTrajectory(robot, obstacle.get())) {
      collision = true;
      break;
    }
  }
  if (!collision) return;  // no collision for this robot, check others

  static int coll_i = 0;
  // std::cout << "Collision Detected: " << coll_i++ << std::endl;

  SpliceTrajectoryGen::SpliceGenRequest spliceGenReq{
      .start = robot->position,
      .target = robot->getTarget(),
      .initial_vel = robot->velocity,
      .rotation = robot->rotation,
      .target_rotation = 45,  // TODO: Fix this
      .initial_ang_vel = robot->ang_vel,
      .last_chosen_intermediate_point = robot->last_chosen_intermediate_target,
      .start_time = sim_clock,
      .random_gen = random_gen};

  SpliceTrajectoryGen spliceGen(spliceGenReq);

  std::optional<SpliceTrajectory> spliceTraj;
  bool isTrajValid = false;

  while ((spliceTraj = spliceGen.generate()) != std::nullopt) {
    // change our robot's trajectory from linear to splice
    robot->trajectory = std::make_unique<SpliceTrajectory>(spliceTraj.value());

    // Check if the trajectory is valid for all obstacles
    bool candidate_collide = false;
    for (auto& obstacle : traj_obstacles) {
      if (isCollisionOnTrajectory(robot, obstacle.get())) {
        candidate_collide = true;
        break;
      }
    }

    if (!candidate_collide) {
      isTrajValid = true;
      robot->last_chosen_intermediate_target =
          spliceTraj->getIntermediateTarget();
      break;
    }
  }

  if (!isTrajValid) {
    std::cout << "NO Trajectory found!! FULL BREAK; Current target: "
              << robot->getTarget().x << ", " << robot->getTarget().y
              << std::endl;
    robot->trajectory = std::make_unique<LinearTrajectory>(LinearTrajectory(
        sim_clock, robot->position, robot->position, robot->rotation,
        robot->velocity, robot->ang_vel, robot->rotation));
  }
}

void Game::assignRobotRoles() {
  bool someone_active = false;

  for (Robot* robot : team1_players) {
    auto s = robot->getState();
    if (s == RobotState::GrabbingBall || s == RobotState::ReceivingBall ||
        s == RobotState::ApproachingStationaryBall) {
      someone_active = true;
      break;
    }
  }
  if (someone_active) return;

  int nearest_robot_index = 0;
  double min_dist = std::numeric_limits<double>::infinity();

  // // DEBUG TODO: temp
  static int last_ball_grabber = -1;

  for (int i = 0; i < team1_players.size(); i++) {
    if (i == last_ball_grabber) continue;

    Robot* robot = team1_players[i];

    double dist = glm::length(ball->position - robot->position);
    if (dist < min_dist) {
      min_dist = dist;
      nearest_robot_index = i;
    }
  }

  bool ball_moving = glm::length(ball->velocity) > 1.0f;
  if (ball_moving) {
    team1_players[nearest_robot_index]->setState(RobotState::ReceivingBall);
    cout << "Nearest robot set to: Receiving ball" << endl;
  } else {
    team1_players[nearest_robot_index]->setState(
        RobotState::ApproachingStationaryBall);
    cout << "Nearest robot set to: Approaching ball" << endl;
  }

  last_ball_grabber = nearest_robot_index;
}

// -------- EVENT MANAGEMENT

void Game::OnKeyPressed(const KeyPressedEvent& e) {
  // e.KeyCode is a GLFW key code, e.g. GLFW_KEY_W
  m_KeysDown.insert(e.KeyCode);
}

void Game::OnKeyReleased(const KeyReleasedEvent& e) {
  m_KeysDown.erase(e.KeyCode);
}

bool Game::isKeyDown(int keyCode) const {
  return m_KeysDown.contains(keyCode);
}