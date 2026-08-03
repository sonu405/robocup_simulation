#pragma once
#include <algorithm>
#include <array>
#include <memory>
#include <unordered_map>
#include <vector>

#include "Robot.h"
#include "RoleConfig.h"

using std::unique_ptr;
using std::unordered_map;
using std::vector;


// Each play can have one Role type for each robot or multiple Roles of the same
// type.

// Role assignment is done by the RoleAssigner module.
// RoleAssigner: when to switch roles and assign an appropriate number of roles
// to each play.

class RoleAssigner {
 public:

  void assign(vector<Robot*> availableRobots); 
};