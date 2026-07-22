#ifndef LINERENDERER_H
#define LINERENDERER_H
#include <glm/glm.hpp>
#include "Shaders.h"

using glm::vec2;

class LineRenderer {
 public:
    LineRenderer(Shader shader);
    ~LineRenderer();

    // Draws a single line segment from start to end
    void DrawLine(vec2 start, vec2 end,
                  glm::vec3 color = glm::vec3(1.0f, 1.0f, 0.0f), float alpha = 1.0f);

    // Optional: set once if line width > 1 is supported on your driver
    void SetLineWidth(float width);

 private:
    Shader shader;
    unsigned int VAO, VBO;
    float lineWidth = 1.0f;

    void initRenderData();
};
#endif