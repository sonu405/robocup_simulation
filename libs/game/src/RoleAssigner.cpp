#include "RoleAssigner.h"


void RoleAssigner::assign(vector<Robot*> availableRobots) 
{
    auto sorted = kRoles;
    std::sort(sorted.begin(), sorted.end(), [](auto& a, auto& b) {
      return a.priority > b.priority;
    });

    vector<Robot*> pool = availableRobots;
    unordered_map<RoleType, int> countAssigned;

    auto fillTo = [&](RoleType type, int target) {
        for (auto it = pool.begin(); it != pool.end() && countAssigned[type] < target; ) {

            // Walk through the availalble robots to see if anyone's previous role is same as the role 
            // currently being assigned
            auto prev = (*it)->previous_role;
            if (prev == type) {
                (*it)->curr_role = type;
                countAssigned[type]++;
                it = pool.erase(it);
            }else {
                ++it;
            }
        }

        // No one previously had the type currently being assigned to assign randomly 
        for (auto it = pool.begin(); it != pool.end() && countAssigned[type] < target; ) {
            (*it)->curr_role = type;
            countAssigned[type]++;
            it = pool.erase(it);
        }
    };



    for (auto& r: sorted) fillTo(r.type, r.minBots);
    for (auto& r: sorted) fillTo(r.type, r.desiredBots);
    for (auto& r: sorted) fillTo(r.type, r.maxBots);

    for (Robot* r: availableRobots) {
        r->previous_role = r->curr_role;
    }
  }
