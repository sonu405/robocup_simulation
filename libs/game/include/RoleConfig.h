#pragma once

#include <array>
#include <ostream>

enum class RolePriority { LOWEST, MEDIUM, HIGH, HIGHEST };

// robots store these
enum class RoleType { Offense, Defense, Keeper, Support, None };

struct RoleConfig {
  RoleType type;
  RolePriority priority;
  int minBots;
  int desiredBots;
  int maxBots;
};

constexpr std::array<RoleConfig, 4> kRoles = {{
    {RoleType::Keeper, RolePriority::HIGHEST, 1, 1, 1},
    {RoleType::Offense, RolePriority::HIGH, 1, 1, 1},
    {RoleType::Defense, RolePriority::MEDIUM, 0, 1, 1},
    {RoleType::Support, RolePriority::LOWEST, 0, 2, 2},
}};