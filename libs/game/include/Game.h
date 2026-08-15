#ifndef GAME_H
#define GAME_H

#include <asio.hpp>
#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/type_ptr.hpp>
#include <random>
#include <unordered_set>
#include <vector>

#include "AIMode.h"
#include "Ball.h"
#include "EventBus.h"
#include "GameContext.h"
#include "GameObject.h"
#include "LineRenderer.h"
#include "MouseMode.h"
#include "ResourceManager.h"
#include "Robot.h"
#include "SystemConstants.h"
#include "TrajectoryObstacle.h"
#include "Window.h"

enum GameState { GAME_ACTIVE, GAME_MENU, GAME_WIN };

enum Direction { UP, RIGHT, DOWN, LEFT };

typedef std::tuple<bool, Direction, glm::vec2> Collision;

using ModeVariant = std::variant<MouseMode, AIMode>;

class Game {
 public:
  explicit Game();
  ~Game();
  void ProcessInput(double dt, double posX, double posY, double theta);
  void Update(double dt);
  void Exit();

  bool Running();

  const std::vector<Robot*>& GetTeam1Players() const;

  //        --------- EVENT MANAGEMENT ---------
  void OnKeyPressed(const KeyPressedEvent& e);
  void OnKeyReleased(const KeyReleasedEvent& e);
  bool isKeyDown(int keyCode) const;

  void tick(float dt);

  //        --------- HELPERS ---------

  template <typename T>
    requires(std::same_as<T, float> || std::same_as<T, vec2>)
  static T metersToPixels(T x) {
    return x * SystemConstants::PIXELS_PER_METER;
  }

  template <typename T>
    requires(std::same_as<T, float> || std::same_as<T, vec2>)
  static T pixelsToMeters(T x) {
    return x / SystemConstants::PIXELS_PER_METER;
  }

 private:
  void DoCollisions();
  void Render();
  void UpdateSimulation(double dt);
  void Cleanup();

  void HandleManualKick();
  void UpdateAutoStrategy(GameObject* movableBot, double dt);
  void UpdateManualMotion(GameObject* robot, double dt);
  void ProcessPlayerInput(GameObject* player, double dt, double posX,
                          double posY, double theta);
  void HandleBallCollision(GameObject* player);
  void HandleBotCollision(GameObject* p1, GameObject* p2);
  // For random movement of all the robots; This is required for testing during
  // writing of path planning code.
  void UpdateRandomRobotMovement(double dt);
  void generateRandomTrajectoriesForRobots(double dt);
  void MoveRobotToBall_testing();
  // bool isCollidingWithTeam(GameObject* robot);
  bool isCollisionOnTrajectory(GameObject* robot, IObstacle* obstacle);

  void HandleBallMotion(double dt);

  /*
  This function assumes that the target is already set and all
  it does is generate a linear trajectory if valid or else fall
  back to a splice trajectory.
  */
  void generateRobotTrajectory(Robot* robot);
  void assignRobotRoles();

  static ResourceManager LoadResources();

  Ball* ball;
  std::vector<Robot*> team1_players;
  std::vector<Robot*> team2_players;
  GameState state;

  // Graphics
  // This contains the bus, everyone using the bus must be
  // initalized after the game_window so that they die before the
  // bus leaves this world.

  // The OpenGL functions are also intiialized there so texture users
  // must come before this
  Window game_window;
  unsigned int level;
  ResourceManager resource_manager;
  SpriteRenderer* renderer;
  LineRenderer* line_renderer;

  bool is_auto_mode = true;
  bool passive = false;

  // Global Clock for trajectories
  double sim_clock = 0;

  std::mt19937 random_gen{std::random_device{}()};

  //        --------- EVENT MANAGEMENT ---------
  std::unordered_set<int> m_KeysDown;
  // Following connections are beacuse EventBus needs us to store Connections
  // for the events we have subscribed to.
  Connection m_KeyPressedConn;
  Connection m_KeyReleasedConn;

  // Mananging modes
  GameContext ctx_;
  ModeVariant mode_;
};

#endif