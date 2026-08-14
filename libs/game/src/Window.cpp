#include "Window.h"

#include <memory>

#include "Event.h"
#include "EventBus.h"
#include "GLFW/glfw3.h"

bool keys[1024] = {};
bool keys_processed[1024] = {};

void Window::FramebufferSizeCallback(GLFWwindow* window, int width,
                                     int height) {
  glViewport(0, 0, width, height);
}


void Window::KeyCallback(GLFWwindow* gl_window, int key, int scancode,
                         int action, int mode) {
  if (key == GLFW_KEY_ESCAPE && action == GLFW_PRESS)
    glfwSetWindowShouldClose(gl_window, true);

  if (key >= 0 && key < 1024) {
    if (action == GLFW_PRESS)
      keys[key] = true;
    else if (action == GLFW_RELEASE) {
      keys[key] = false;
      keys_processed[key] = false;
    }
  }
}

Window::Window(int Width, int Height, const char* title) {
  m_Bus = std::make_shared<EventBus>();

  if (!glfwInit()) {
    throw std::runtime_error("Failed to initialize GLFW");
  }
  std::cout << "[INFO] [Window]: GLFW Initialized" << std::endl;
  glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
  glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
  glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
  glfwWindowHint(GLFW_RESIZABLE, false);
  m_Window = glfwCreateWindow(Width, Height, title, nullptr, nullptr);

  if (m_Window == nullptr) {
    throw std::runtime_error("[ERROR] [Window]: Failed to create GLFW window");
  }

  // Store in WindowData
  m_Data.Bus = m_Bus;
  m_Data.Width = Width;
  m_Data.Height = Height;

  // glfw will give us back the pointer m_Data whenever we call the callbacks
  // for this window. This is useful because we want the access to the m_Bus in
  // those callbacks.
  glfwSetWindowUserPointer(m_Window, &m_Data);

  std::cout << "[INFO] [Window]: Window created successfully" << std::endl;
  glfwMakeContextCurrent(m_Window);

  if (!gladLoadGL((GLADloadfunc)glfwGetProcAddress)) {
    throw std::runtime_error("[ERROR] [Window]: Failed to initialize GLAD");
    return;
  }
  std::cout << "[INFO] [Window]: GLAD Initialized" << std::endl;
  std::cout << "[INFO] [Window]: OpenGL Version: " << glGetString(GL_VERSION)
            << std::endl;

  glfwSetFramebufferSizeCallback(m_Window, FramebufferSizeCallback);

  int fb_width, fb_height;
  glfwGetFramebufferSize(m_Window, &fb_width, &fb_height);
  glViewport(0, 0, fb_width, fb_height);
  glEnable(GL_BLEND);
  glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);

  InstallCallbacks();
}

Window::~Window() {
  if (m_Window) glfwDestroyWindow(m_Window);
}

void Window::InstallCallbacks() {
  glfwSetKeyCallback(m_Window, [](GLFWwindow* w, int key, int /*scancode*/,
                                  int action, int /*mods*/) {
    auto* data = static_cast<WindowData*>(glfwGetWindowUserPointer(w));

    if (!data || !data->Bus) return;

    if (action == GLFW_PRESS) {
      data->Bus->Publish(KeyPressedEvent{key, 0});
      std::cout << "REACHED THE KEY PRESS" << std::endl;
    } else if (action == GLFW_REPEAT) {
      data->Bus->Publish(KeyPressedEvent{key, 1});
    } else if (action == GLFW_RELEASE) {
      data->Bus->Publish(KeyReleasedEvent{key});
    }
  });

  glfwSetMouseButtonCallback(
      m_Window, [](GLFWwindow* w, int button, int action, int /*mods*/) {
        auto* data = static_cast<WindowData*>(glfwGetWindowUserPointer(w));
        std::cout << "DID REACHE HERE" << std::endl;
        if (!data || !data->Bus) return;

        if (action == GLFW_PRESS) {
          double x, y;
          std::cout << "REACHED THE MOUSE PRESS" << std::endl;
          glfwGetCursorPos(w, &x, &y);
          data->Bus->Publish(MouseClickEvent{ vec2(x, y) });
        } 
      });
}