#pragma once

#include "GameContext.h"
#include "EventBus.h"

class AIMode{
public:
    AIMode(GameContext& ctx, std::shared_ptr<EventBus> bus);
    void onUpdate(GameContext& ctx, double dt) const;
};