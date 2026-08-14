#pragma once

#include "EventBus.h"
#include "GameContext.h"

class MouseMode {
 public:
  MouseMode(GameContext& ctx, std::shared_ptr<EventBus> bus);

  MouseMode(const MouseMode&) = delete;
  MouseMode& operator=(const MouseMode&) = delete;
  MouseMode(MouseMode&&) = delete;
  MouseMode& operator=(MouseMode&&) = delete;

  void onUpdate(GameContext& ctx, double dt) const;

 private:
  Connection m_MouseClickConn;
  GameContext& ctx_;

  void onMouseClick(const MouseClickEvent& e);
};
