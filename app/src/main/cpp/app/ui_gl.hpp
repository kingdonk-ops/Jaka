// Draws ui::Ui's vertex batch with OpenGL ES 3: rounded rectangles anti-aliased from their distance function, and
// text from the signed-distance-field font atlas. Blending is premultiplied alpha, like the rest of the app.
#pragma once
#include <GLES3/gl3.h>

#include <string>

#include "gfx.hpp"
#include "ui.hpp"

namespace ui {

struct Gl {
    GLuint prog = 0, vao = 0, vbo = 0, tex = 0;
    GLint u_mvp = -1, u_gamma = -1, u_tex = -1;
    size_t cap = 0;

    bool init(const Font* font, std::string& err) {
        const char* vs = R"(#version 300 es
layout(location=0) in vec3 p; layout(location=1) in vec2 uv; layout(location=2) in vec4 col; layout(location=3) in vec4 prm;
uniform mat4 mvp; out vec2 v_uv; out vec4 v_col; flat out vec4 v_prm;
void main() { v_uv = uv; v_col = col; v_prm = prm; gl_Position = mvp * vec4(p, 1.0); })";
        const char* fs = R"(#version 300 es
precision highp float;
in vec2 v_uv; in vec4 v_col; flat in vec4 v_prm; uniform sampler2D tex; uniform float gamma; out vec4 o;
float box(vec2 q, vec2 h, float r) { vec2 d = abs(q) - h + r; return length(max(d, 0.0)) + min(max(d.x, d.y), 0.0) - r; }
void main() {
  float a;
  if (v_prm.w > 0.5 && v_prm.w < 1.5) {          // glyph
    float s = texture(tex, v_uv).r + v_prm.z;
    float w = max(fwidth(s) * 0.75, 1e-4);
    a = smoothstep(0.5 - w, 0.5 + w, s);
  } else {                                        // rounded rect, filled or outlined
    float d = box(v_uv, v_prm.xy, v_prm.z), w = max(fwidth(d), 1e-4);
    a = clamp(0.5 - d / w, 0.0, 1.0);
    if (v_prm.w >= 2.0) a *= clamp(0.5 + (d + (v_prm.w - 2.0)) / w, 0.0, 1.0);
  }
  float al = v_col.a * a;
  if (al < 0.003) discard;
  o = vec4(pow(v_col.rgb, vec3(gamma)) * al, al);
})";
        prog = glCreateProgram();
        glAttachShader(prog, gx::Shader::compile(GL_VERTEX_SHADER, vs, err));
        glAttachShader(prog, gx::Shader::compile(GL_FRAGMENT_SHADER, fs, err));
        glLinkProgram(prog);
        GLint ok = 0;
        glGetProgramiv(prog, GL_LINK_STATUS, &ok);
        if (!ok) { char log[1024]; glGetProgramInfoLog(prog, sizeof log, nullptr, log); err += log; return false; }
        u_mvp = glGetUniformLocation(prog, "mvp");
        u_gamma = glGetUniformLocation(prog, "gamma");
        u_tex = glGetUniformLocation(prog, "tex");

        glGenTextures(1, &tex);
        glBindTexture(GL_TEXTURE_2D, tex);
        glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
        if (font && !font->pix.empty()) glTexImage2D(GL_TEXTURE_2D, 0, GL_R8, font->W, font->H, 0, GL_RED, GL_UNSIGNED_BYTE, font->pix.data());
        else { uint8_t z = 0; glTexImage2D(GL_TEXTURE_2D, 0, GL_R8, 1, 1, 0, GL_RED, GL_UNSIGNED_BYTE, &z); }
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);

        glGenVertexArrays(1, &vao);
        glGenBuffers(1, &vbo);
        glBindVertexArray(vao);
        glBindBuffer(GL_ARRAY_BUFFER, vbo);
        const GLsizei stride = kVertFloats * sizeof(float);
        const int size[4] = {3, 2, 4, 4}, off[4] = {0, 3, 5, 9};
        for (int i = 0; i < 4; i++) {
            glEnableVertexAttribArray(i);
            glVertexAttribPointer(i, size[i], GL_FLOAT, GL_FALSE, stride, reinterpret_cast<void*>(off[i] * sizeof(float)));
        }
        glBindVertexArray(0);
        return err.empty();
    }

    // Draws on top of what is there (depth-tested against the scene, no depth writes), in submission order.
    void draw(const std::vector<float>& v, const gx::Mat4& mvp, float gamma) {
        if (v.empty() || !prog) return;
        glUseProgram(prog);
        glUniformMatrix4fv(u_mvp, 1, GL_FALSE, mvp.m);
        glUniform1f(u_gamma, gamma);
        glActiveTexture(GL_TEXTURE0);
        glBindTexture(GL_TEXTURE_2D, tex);
        glUniform1i(u_tex, 0);
        glBindVertexArray(vao);
        glBindBuffer(GL_ARRAY_BUFFER, vbo);
        size_t bytes = v.size() * sizeof(float);
        if (bytes > cap) { cap = bytes * 2; glBufferData(GL_ARRAY_BUFFER, static_cast<GLsizeiptr>(cap), nullptr, GL_DYNAMIC_DRAW); }
        glBufferSubData(GL_ARRAY_BUFFER, 0, static_cast<GLsizeiptr>(bytes), v.data());
        glEnable(GL_BLEND);
        glBlendFunc(GL_ONE, GL_ONE_MINUS_SRC_ALPHA);
        glDepthMask(GL_FALSE);
        glDepthFunc(GL_LEQUAL);
        glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(v.size() / kVertFloats));
        glDepthMask(GL_TRUE);
        glDepthFunc(GL_LESS);
        glBindVertexArray(0);
    }
};

}  // namespace ui
