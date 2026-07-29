#include "LineRenderer.h"
#include <glad/glad.h> 

LineRenderer::LineRenderer(Shader shader) : shader(shader) {
    initRenderData();
}

LineRenderer::~LineRenderer() {
    glDeleteVertexArrays(1, &VAO);
    glDeleteBuffers(1, &VBO);
}

void LineRenderer::initRenderData() {
    glGenVertexArrays(1, &VAO);
    glGenBuffers(1, &VBO);

    glBindVertexArray(VAO);
    glBindBuffer(GL_ARRAY_BUFFER, VBO);

    // 2 points * 2 floats each, updated every draw call
    glBufferData(GL_ARRAY_BUFFER, sizeof(float) * 4, nullptr, GL_DYNAMIC_DRAW);

    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 2 * sizeof(float), (void*)0);
    glEnableVertexAttribArray(0);

    glBindBuffer(GL_ARRAY_BUFFER, 0);
    glBindVertexArray(0);
}

void LineRenderer::SetLineWidth(float width) {
    lineWidth = width;
}

void LineRenderer::DrawLine(glm::vec2 start, glm::vec2 end, glm::vec3 color, float alpha) {
    float vertices[4] = {
        start.x, start.y,
        end.x,   end.y
    };

    shader.Use();
    shader.SetVector3f("lineColor", color);
    shader.SetFloat("lineAlpha", alpha);
    // projection matrix — set this the same way SpriteRenderer does,
    // e.g. shader.SetMatrix4("projection", this->projection);

    glBindVertexArray(VAO);
    glBindBuffer(GL_ARRAY_BUFFER, VBO);
    glBufferSubData(GL_ARRAY_BUFFER, 0, sizeof(vertices), vertices);

    glLineWidth(lineWidth); // note: >1.0 may be clamped/ignored on core profile
    glDrawArrays(GL_LINES, 0, 2);

    glBindVertexArray(0);
}