#pragma once

#include "Robot.h"
#include "GameConfig.h"

#include "MouseMode.h"
#include "AIMode.h"
#include "GameContext.h"

template <typename M>
concept GameMode = requires (M m, GameContext& ctx, double dt) {
    {m.onUpdate(ctx, dt)};
};


static_assert(GameMode<MouseMode>);
static_assert(GameMode<AIMode>);