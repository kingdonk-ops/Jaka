// Minimal OpenGL ES 3 drawing: shaded primitives, binary STL meshes, and a 5x7 bitmap font.
#pragma once
#include <GLES3/gl3.h>

#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <algorithm>
#include <cstring>
#include <string>
#include <vector>

#include "kin.hpp"

namespace gx {

struct Mat4 { float m[16]; };  // column-major, m[col*4+row]

inline Mat4 ident() { Mat4 r{}; r.m[0] = r.m[5] = r.m[10] = r.m[15] = 1; return r; }
inline Mat4 mul(const Mat4& a, const Mat4& b) {
    Mat4 r{};
    for (int c = 0; c < 4; c++)
        for (int rr = 0; rr < 4; rr++) {
            float s = 0;
            for (int k = 0; k < 4; k++) s += a.m[k * 4 + rr] * b.m[c * 4 + k];
            r.m[c * 4 + rr] = s;
        }
    return r;
}
inline Mat4 translate(float x, float y, float z) { Mat4 r = ident(); r.m[12] = x; r.m[13] = y; r.m[14] = z; return r; }
inline Mat4 scale(float x, float y, float z) { Mat4 r{}; r.m[0] = x; r.m[5] = y; r.m[10] = z; r.m[15] = 1; return r; }
inline Mat4 from_pose(const tk::M3& R, tk::V3 p) {
    Mat4 r = ident();
    for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) r.m[j * 4 + i] = static_cast<float>(R.m[i][j]);
    r.m[12] = static_cast<float>(p.x); r.m[13] = static_cast<float>(p.y); r.m[14] = static_cast<float>(p.z);
    return r;
}
inline Mat4 invert_rigid(const Mat4& a) {
    Mat4 r = ident();
    for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) r.m[j * 4 + i] = a.m[i * 4 + j];
    for (int i = 0; i < 3; i++) r.m[12 + i] = -(r.m[i] * a.m[12] + r.m[4 + i] * a.m[13] + r.m[8 + i] * a.m[14]);
    return r;
}
// OpenXR asymmetric field of view (radians) -> OpenGL projection.
inline Mat4 projection(float l, float r, float u, float d, float n, float f) {
    float tl = std::tan(l), tr = std::tan(r), tu = std::tan(u), td = std::tan(d);
    float w = tr - tl, h = tu - td;
    Mat4 m{};
    m.m[0] = 2 / w; m.m[8] = (tr + tl) / w;
    m.m[5] = 2 / h; m.m[9] = (tu + td) / h;
    m.m[10] = -(f + n) / (f - n); m.m[14] = -2 * f * n / (f - n);
    m.m[11] = -1;
    return m;
}
// Unit cylinder (y from 0 to 1, diameter 1) stretched from a to b, world coordinates.
inline Mat4 segment(tk::V3 a, tk::V3 b, float diameter) {
    tk::V3 d = b - a;
    double len = tk::norm(d);
    if (len < 1e-9) return scale(0, 0, 0);
    tk::V3 y = d * (1.0 / len), ref = std::fabs(y.y) < 0.9 ? tk::V3{0, 1, 0} : tk::V3{1, 0, 0};
    tk::V3 x = tk::cross(ref, y);
    x = x * (1.0 / tk::norm(x));
    tk::V3 z = tk::cross(x, y);
    tk::M3 R;
    for (int i = 0; i < 3; i++) { R.m[i][0] = x[i]; R.m[i][1] = y[i]; R.m[i][2] = z[i]; }
    return mul(from_pose(R, a), scale(diameter, static_cast<float>(len), diameter));
}

struct Color { float r, g, b, a; };

struct Mesh {
    GLuint vao = 0, vbo = 0;
    GLsizei count = 0;
    void upload(const std::vector<float>& v, GLenum usage = GL_STATIC_DRAW) {  // pos3 + normal3 per vertex
        if (!vao) { glGenVertexArrays(1, &vao); glGenBuffers(1, &vbo); }
        glBindVertexArray(vao);
        glBindBuffer(GL_ARRAY_BUFFER, vbo);
        glBufferData(GL_ARRAY_BUFFER, static_cast<GLsizeiptr>(v.size() * sizeof(float)), v.data(), usage);
        glEnableVertexAttribArray(0);
        glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 24, reinterpret_cast<void*>(0));
        glEnableVertexAttribArray(1);
        glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, 24, reinterpret_cast<void*>(12));
        glBindVertexArray(0);
        count = static_cast<GLsizei>(v.size() / 6);
    }
};

inline void push_tri(std::vector<float>& v, const float* a, const float* b, const float* c) {
    float u[3] = {b[0] - a[0], b[1] - a[1], b[2] - a[2]}, w[3] = {c[0] - a[0], c[1] - a[1], c[2] - a[2]};
    float n[3] = {u[1] * w[2] - u[2] * w[1], u[2] * w[0] - u[0] * w[2], u[0] * w[1] - u[1] * w[0]};
    float l = std::sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
    if (l > 0) for (float& x : n) x /= l;
    for (const float* p : {a, b, c}) v.insert(v.end(), {p[0], p[1], p[2], n[0], n[1], n[2]});
}

inline std::vector<float> cube_verts() {
    std::vector<float> v;
    float c[8][3];
    for (int i = 0; i < 8; i++) { c[i][0] = (i & 1) ? .5f : -.5f; c[i][1] = (i & 2) ? .5f : -.5f; c[i][2] = (i & 4) ? .5f : -.5f; }
    int f[6][4] = {{0, 2, 3, 1}, {4, 5, 7, 6}, {0, 1, 5, 4}, {2, 6, 7, 3}, {0, 4, 6, 2}, {1, 3, 7, 5}};
    for (auto& q : f) { push_tri(v, c[q[0]], c[q[1]], c[q[2]]); push_tri(v, c[q[0]], c[q[2]], c[q[3]]); }
    return v;
}

inline std::vector<float> cylinder_verts(int n = 20) {  // y 0..1, radius 0.5, smooth sides
    std::vector<float> v;
    for (int i = 0; i < n; i++) {
        float a0 = 6.2831853f * i / n, a1 = 6.2831853f * (i + 1) / n;
        float x0 = .5f * std::cos(a0), z0 = .5f * std::sin(a0), x1 = .5f * std::cos(a1), z1 = .5f * std::sin(a1);
        float nx0 = std::cos(a0), nz0 = std::sin(a0), nx1 = std::cos(a1), nz1 = std::sin(a1);
        v.insert(v.end(), {x0, 0, z0, nx0, 0, nz0, x1, 1, z1, nx1, 0, nz1, x1, 0, z1, nx1, 0, nz1,
                           x0, 0, z0, nx0, 0, nz0, x0, 1, z0, nx0, 0, nz0, x1, 1, z1, nx1, 0, nz1});
        v.insert(v.end(), {0, 1, 0, 0, 1, 0, x1, 1, z1, 0, 1, 0, x0, 1, z0, 0, 1, 0,
                           0, 0, 0, 0, -1, 0, x0, 0, z0, 0, -1, 0, x1, 0, z1, 0, -1, 0});
    }
    return v;
}

inline std::vector<float> sphere_verts(int st = 12, int sl = 20) {  // radius 0.5
    std::vector<float> v;
    auto P = [&](int i, int j, float* o) {
        float th = 3.14159265f * i / st, ph = 6.2831853f * j / sl;
        o[0] = std::sin(th) * std::cos(ph); o[1] = std::cos(th); o[2] = std::sin(th) * std::sin(ph);
    };
    for (int i = 0; i < st; i++)
        for (int j = 0; j < sl; j++) {
            float a[3], b[3], c[3], d[3];
            P(i, j, a); P(i + 1, j, b); P(i + 1, j + 1, c); P(i, j + 1, d);
            for (float* p : {a, b, c, d, a, c}) v.insert(v.end(), {p[0] * .5f, p[1] * .5f, p[2] * .5f, p[0], p[1], p[2]});
        }
    return v;
}

// Binary STL -> vertices. Returns empty if the file is missing or malformed.
inline std::vector<float> load_stl(const std::string& path, std::string& err) {
    std::vector<float> v;
    FILE* f = std::fopen(path.c_str(), "rb");
    if (!f) return v;
    char hdr[80];
    uint32_t n = 0;
    if (std::fread(hdr, 1, 80, f) != 80 || std::fread(&n, 4, 1, f) != 1 || n == 0 || n > 3000000) {
        err = path + ": not a binary STL";
        std::fclose(f);
        return v;
    }
    v.reserve(static_cast<size_t>(n) * 18);
    for (uint32_t i = 0; i < n; i++) {
        float t[12];
        uint16_t attr;
        if (std::fread(t, 4, 12, f) != 12 || std::fread(&attr, 2, 1, f) != 1) { err = path + ": truncated"; v.clear(); break; }
        push_tri(v, t + 3, t + 6, t + 9);  // recompute normals; some exporters leave them zero
    }
    std::fclose(f);
    return v;
}

// 5x7 font, ASCII 32..90, one byte per column, bit 0 = top row.
static const uint8_t kFont[59][5] = {
    {0, 0, 0, 0, 0}, {0, 0, 0x5F, 0, 0}, {0, 7, 0, 7, 0}, {0x14, 0x7F, 0x14, 0x7F, 0x14}, {0x24, 0x2A, 0x7F, 0x2A, 0x12},
    {0x23, 0x13, 8, 0x64, 0x62}, {0x36, 0x49, 0x55, 0x22, 0x50}, {0, 5, 3, 0, 0}, {0, 0x1C, 0x22, 0x41, 0}, {0, 0x41, 0x22, 0x1C, 0},
    {8, 0x2A, 0x1C, 0x2A, 8}, {8, 8, 0x3E, 8, 8}, {0, 0x50, 0x30, 0, 0}, {8, 8, 8, 8, 8}, {0, 0x60, 0x60, 0, 0},
    {0x20, 0x10, 8, 4, 2}, {0x3E, 0x51, 0x49, 0x45, 0x3E}, {0, 0x42, 0x7F, 0x40, 0}, {0x42, 0x61, 0x51, 0x49, 0x46},
    {0x21, 0x41, 0x45, 0x4B, 0x31}, {0x18, 0x14, 0x12, 0x7F, 0x10}, {0x27, 0x45, 0x45, 0x45, 0x39}, {0x3C, 0x4A, 0x49, 0x49, 0x30},
    {1, 0x71, 9, 5, 3}, {0x36, 0x49, 0x49, 0x49, 0x36}, {6, 0x49, 0x49, 0x29, 0x1E}, {0, 0x36, 0x36, 0, 0}, {0, 0x56, 0x36, 0, 0},
    {0, 8, 0x14, 0x22, 0x41}, {0x14, 0x14, 0x14, 0x14, 0x14}, {0x41, 0x22, 0x14, 8, 0}, {2, 1, 0x51, 9, 6}, {0x32, 0x49, 0x79, 0x41, 0x3E},
    {0x7E, 0x11, 0x11, 0x11, 0x7E}, {0x7F, 0x49, 0x49, 0x49, 0x36}, {0x3E, 0x41, 0x41, 0x41, 0x22}, {0x7F, 0x41, 0x41, 0x22, 0x1C},
    {0x7F, 0x49, 0x49, 0x49, 0x41}, {0x7F, 9, 9, 1, 1}, {0x3E, 0x41, 0x41, 0x51, 0x32}, {0x7F, 8, 8, 8, 0x7F}, {0, 0x41, 0x7F, 0x41, 0},
    {0x20, 0x40, 0x41, 0x3F, 1}, {0x7F, 8, 0x14, 0x22, 0x41}, {0x7F, 0x40, 0x40, 0x40, 0x40}, {0x7F, 2, 4, 2, 0x7F}, {0x7F, 4, 8, 0x10, 0x7F},
    {0x3E, 0x41, 0x41, 0x41, 0x3E}, {0x7F, 9, 9, 9, 6}, {0x3E, 0x41, 0x51, 0x21, 0x5E}, {0x7F, 9, 0x19, 0x29, 0x46}, {0x46, 0x49, 0x49, 0x49, 0x31},
    {1, 1, 0x7F, 1, 1}, {0x3F, 0x40, 0x40, 0x40, 0x3F}, {0x1F, 0x20, 0x40, 0x20, 0x1F}, {0x7F, 0x20, 0x18, 0x20, 0x7F}, {0x63, 0x14, 8, 0x14, 0x63},
    {3, 4, 0x78, 4, 3}, {0x61, 0x51, 0x49, 0x45, 0x43}};

// Text as quads in the XY plane (facing +Z), 1 unit per font pixel, first line's top at y=0, growing down.
inline std::vector<float> text_verts(const std::vector<std::string>& lines) {
    std::vector<float> v;
    for (size_t li = 0; li < lines.size(); li++)
        for (size_t ci = 0; ci < lines[li].size(); ci++) {
            int ch = std::toupper(static_cast<unsigned char>(lines[li][ci]));
            if (ch < 32 || ch > 90) ch = '?';
            for (int col = 0; col < 5; col++)
                for (int row = 0; row < 7; row++)
                    if (kFont[ch - 32][col] & (1 << row)) {
                        float x = static_cast<float>(ci * 6 + col), y = -static_cast<float>(li * 9 + row);
                        float a[3] = {x, y - 1, 0}, b[3] = {x + 1, y - 1, 0}, c[3] = {x + 1, y, 0}, d[3] = {x, y, 0};
                        push_tri(v, a, b, c);
                        push_tri(v, a, c, d);
                    }
        }
    return v;
}

// Word-wraps text into lines of at most `w` characters.
inline void wrap(const std::string& s, size_t w, std::vector<std::string>& out, size_t max_lines) {
    std::string line;
    size_t i = 0;
    while (i < s.size() && out.size() < max_lines) {
        size_t sp = s.find(' ', i);
        std::string word = s.substr(i, sp == std::string::npos ? std::string::npos : sp - i);
        i = sp == std::string::npos ? s.size() : sp + 1;
        while (word.size() > w) { if (!line.empty()) { out.push_back(line); line.clear(); } out.push_back(word.substr(0, w)); word = word.substr(w); }
        if (line.size() + word.size() + (line.empty() ? 0 : 1) > w) { out.push_back(line); line.clear(); }
        line += (line.empty() ? "" : " ") + word;
    }
    if (!line.empty() && out.size() < max_lines) out.push_back(line);
}

struct Shader {
    GLuint prog = 0;
    GLint u_mvp = -1, u_model = -1, u_color = -1, u_lit = -1, u_gamma = -1, u_eye = -1;

    static GLuint compile(GLenum type, const char* src, std::string& err) {
        GLuint s = glCreateShader(type);
        glShaderSource(s, 1, &src, nullptr);
        glCompileShader(s);
        GLint ok = 0;
        glGetShaderiv(s, GL_COMPILE_STATUS, &ok);
        if (!ok) { char log[1024]; glGetShaderInfoLog(s, sizeof log, nullptr, log); err += log; }
        return s;
    }

    bool init(std::string& err) {
        const char* vs = R"(#version 300 es
layout(location=0) in vec3 p; layout(location=1) in vec3 n;
uniform mat4 mvp; uniform mat4 model; out vec3 vn; out vec3 wp;
// normalised here, in full precision: the model matrix scales mm to m, and a 0.001-long normal squared underflows
// in the fragment shader's medium precision on the Quest GPU (NaN lighting = a white arm)
void main() { vec3 m = mat3(model) * n; float l = length(m); vn = l > 0.0 ? m / l : vec3(0.0, 1.0, 0.0);
  wp = (model * vec4(p, 1.0)).xyz; gl_Position = mvp * vec4(p, 1.0); })";
        // lit: 0 = flat colour (text, glow), 1 = painted metal (Blinn-Phong + sky/ground ambient)
        const char* fs = R"(#version 300 es
precision highp float;
in vec3 vn; in vec3 wp; uniform vec4 color; uniform float lit; uniform float gamma; uniform vec3 eye; out vec4 o;
void main() {
  vec3 base = pow(color.rgb, vec3(gamma));
  vec3 c = base;
  if (lit > 0.5) {
    vec3 N = length(vn) > 1e-3 ? normalize(vn) : vec3(0.0, 1.0, 0.0);
    vec3 V = normalize(eye - wp);
    if (dot(N, V) < 0.0) N = -N;  // meshes without consistent winding
    vec3 L = normalize(vec3(0.35, 1.0, 0.45));
    vec3 H = normalize(L + V);
    float diff = max(dot(N, L), 0.0);
    float spec = pow(max(dot(N, H), 0.0), 48.0) * 0.55;
    float fill = max(dot(N, normalize(vec3(-0.6, 0.3, -0.7))), 0.0) * 0.25;
    vec3 amb = mix(vec3(0.20, 0.19, 0.18), vec3(0.42, 0.45, 0.50), N.y * 0.5 + 0.5);
    c = base * (amb + 0.75 * diff + fill) + vec3(spec);
  }
  o = vec4(c * color.a, color.a);  // premultiplied alpha
})";
        prog = glCreateProgram();
        glAttachShader(prog, compile(GL_VERTEX_SHADER, vs, err));
        glAttachShader(prog, compile(GL_FRAGMENT_SHADER, fs, err));
        glLinkProgram(prog);
        GLint ok = 0;
        glGetProgramiv(prog, GL_LINK_STATUS, &ok);
        if (!ok) { char log[1024]; glGetProgramInfoLog(prog, sizeof log, nullptr, log); err += log; return false; }
        u_mvp = glGetUniformLocation(prog, "mvp");
        u_model = glGetUniformLocation(prog, "model");
        u_color = glGetUniformLocation(prog, "color");
        u_lit = glGetUniformLocation(prog, "lit");
        u_gamma = glGetUniformLocation(prog, "gamma");
        u_eye = glGetUniformLocation(prog, "eye");
        return err.empty();
    }

    void draw(const Mesh& m, const Mat4& vp, const Mat4& model, Color c, bool lit = true) const {
        if (!m.count) return;
        Mat4 mvp = mul(vp, model);
        glUniformMatrix4fv(u_mvp, 1, GL_FALSE, mvp.m);
        glUniformMatrix4fv(u_model, 1, GL_FALSE, model.m);
        glUniform4f(u_color, c.r, c.g, c.b, c.a);
        glUniform1f(u_lit, lit ? 1.f : 0.f);
        glBindVertexArray(m.vao);
        glDrawArrays(GL_TRIANGLES, 0, m.count);
    }
};

// Smooth shading for STL meshes: each corner gets the average normal of the faces around it that bend by less
// than `crease_deg`, so curved housings look round while sharp edges stay sharp.
inline void smooth_normals(std::vector<float>& v, float crease_deg = 35.f) {
    size_t nv = v.size() / 6;
    if (nv == 0 || nv > 9000000) return;
    std::vector<std::pair<uint64_t, uint32_t>> keys(nv);
    for (size_t i = 0; i < nv; i++) {
        auto q = [&](int k) { return static_cast<uint64_t>(static_cast<int64_t>(std::lround(v[i * 6 + k] * 100.f)) & 0x1FFFFF); };
        keys[i] = {(q(0) << 42) | (q(1) << 21) | q(2), static_cast<uint32_t>(i)};
    }
    std::sort(keys.begin(), keys.end());
    float cmin = std::cos(crease_deg * 3.14159265f / 180.f);
    std::vector<float> out(v);
    for (size_t a = 0; a < nv;) {
        size_t b = a;
        while (b < nv && keys[b].first == keys[a].first) b++;
        for (size_t i = a; i < b; i++) {
            const float* ni = &v[keys[i].second * 6 + 3];
            float s[3] = {0, 0, 0};
            for (size_t j = a; j < b; j++) {
                const float* nj = &v[keys[j].second * 6 + 3];
                if (ni[0] * nj[0] + ni[1] * nj[1] + ni[2] * nj[2] >= cmin) for (int k = 0; k < 3; k++) s[k] += nj[k];
            }
            float l = std::sqrt(s[0] * s[0] + s[1] * s[1] + s[2] * s[2]);
            if (l > 0) for (int k = 0; k < 3; k++) out[keys[i].second * 6 + 3 + k] = s[k] / l;
        }
        a = b;
    }
    v.swap(out);
}

}  // namespace gx
