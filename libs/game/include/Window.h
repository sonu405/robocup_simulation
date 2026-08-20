#ifndef GAME_WINDOW_H
#define GAME_WINDOW_H

#include <iostream>
#include <memory>

#include "EventBus.h"
#include "GLFW/glfw3.h"
#include "SystemConstants.h"
#include "glad/glad.h"

extern bool keys[1024];
extern bool keys_processed[1024];

struct WindowData {
  std::shared_ptr<EventBus> Bus;
  int Width = 0;
  int Height = 0;
};

class Window {
 public:
  Window(int Width = SystemConstants::screen_width, int Height = SystemConstants::screen_height,
         const char* title = "Soccer Simulator");
  ~Window();

  GLFWwindow* GetWindow() { return m_Window; }

  static void KeyCallback(GLFWwindow* window, int key, int scancode, int action, int mode);
  static void FramebufferSizeCallback(GLFWwindow* window, int width, int height);

  // Non-copyable: this owns a GLFWwindow* handle, copying would double-free
  Window(const Window&) = delete;
  Window& operator=(const Window&) = delete;

  GLFWwindow* Handle() const { return m_Window; }
  std::shared_ptr<EventBus> Bus() const { return m_Bus; }

 private:
  WindowData m_Data;
  GLFWwindow* m_Window = nullptr;

  void InstallCallbacks();
};

#endif  // GAME_WINDOW_H