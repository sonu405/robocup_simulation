#ifndef GAME_WINDOW_H
#define GAME_WINDOW_H

#include <iostream>
#include <memory>

#include "EventBus.h"
#include "glad/glad.h"
#include "GLFW/glfw3.h"
#include "SystemConstants.h"

extern bool keys[1024];
extern bool keys_processed[1024];

struct WindowData {
  std::shared_ptr<EventBus> Bus;
  int Width = 0;
  int Height = 0;
};

class Window {
 private:
  WindowData m_Data;
  std::shared_ptr<EventBus> m_Bus;

  void InstallCallbacks();

 public:
  GLFWwindow* m_Window = nullptr;
  Window(int Width, int Height, const char* title);
  ~Window();

  static void KeyCallback(GLFWwindow* window, int key, int scancode, int action,
                          int mode);
  static void FramebufferSizeCallback(GLFWwindow* window, int width,
                                      int height);

  // Non-copyable: this owns a GLFWwindow* handle, copying would double-free
  Window(const Window&) = delete;
  Window& operator=(const Window&) = delete;

  GLFWwindow* Handle() const { return m_Window; }
  std::shared_ptr<EventBus> Bus() const { return m_Bus; }
};

#endif  // GAME_WINDOW_H