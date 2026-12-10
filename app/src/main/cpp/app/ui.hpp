// A small immediate-mode UI for a floating window in VR: buttons, hold-to-run buttons, labels, lights.
// Panel coordinates are millimetres, origin top-left, x right, y down. It only produces vertex batches (one per
// colour) and does hit-testing against a pointer position, so it is unit-tested on a PC; main.cpp draws it.
#pragma once
#include <array>
#include <string>
#include <vector>

#include "gfx.hpp"

namespace ui {

enum Col { Bg, Panel, Btn, BtnHi, Amber, Ok, Danger, White, Grey, Black, Blue, Dim, kCols };
inline gx::Color color(Col c) {
    static const gx::Color t[kCols] = {{0.07f, 0.075f, 0.09f, 0.96f}, {0.13f, 0.14f, 0.17f, 1}, {0.22f, 0.24f, 0.29f, 1},
                                       {0.34f, 0.37f, 0.45f, 1},      {1.0f, 0.72f, 0.12f, 1},   {0.18f, 0.66f, 0.32f, 1},
                                       {0.82f, 0.18f, 0.16f, 1},      {0.95f, 0.95f, 0.97f, 1},  {0.62f, 0.64f, 0.70f, 1},
                                       {0.05f, 0.05f, 0.06f, 1},      {0.25f, 0.55f, 1.0f, 1},   {0.30f, 0.31f, 0.35f, 1}};
    return t[c];
}

struct Pointer {
    bool valid = false;   // ray hits the panel
    float x = 0, y = 0;   // panel mm
    bool press = false, down = false;  // trigger went down this frame / is down
};

class Ui {
public:
    float W = 600, H = 460;
    std::array<std::vector<float>, kCols> fill, text;  // vertex batches (pos3 + normal3), panel mm with y up = -y

    void begin(const Pointer& p) {
        ptr = p;
        for (auto& v : fill) v.clear();
        for (auto& v : text) v.clear();
        id = 0;
        if (!ptr.down) active = -1;
        held_any = false;
    }

    bool hovering(float x, float y, float w, float h) const {
        return ptr.valid && ptr.x >= x && ptr.x <= x + w && ptr.y >= y && ptr.y <= y + h;
    }
    bool pointer_on_panel() const { return ptr.valid && ptr.x >= 0 && ptr.x <= W && ptr.y >= 0 && ptr.y <= H; }

    void rect(float x, float y, float w, float h, Col c, float z = 0) {
        float a[3] = {x, -(y + h), z}, b[3] = {x + w, -(y + h), z}, cc[3] = {x + w, -y, z}, d[3] = {x, -y, z};
        gx::push_tri(fill[c], a, b, cc);
        gx::push_tri(fill[c], a, cc, d);
    }

    // Text at (x, y) top-left; px = mm per font pixel (a character is 6 px wide, a line 9 px high).
    void label(float x, float y, const std::string& s, Col c = White, float px = 2.0f) {
        auto v = gx::text_verts({s});
        for (size_t i = 0; i + 5 < v.size(); i += 6) {
            v[i] = x + v[i] * px;
            v[i + 1] = -y + v[i + 1] * px;
            v[i + 2] = 1.0f;
        }
        text[c].insert(text[c].end(), v.begin(), v.end());
    }
    static float text_w(const std::string& s, float px = 2.0f) { return static_cast<float>(s.size()) * 6 * px - px; }
    void label_c(float x, float y, float w, float h, const std::string& s, Col c, float px = 2.0f) {  // centred
        label(x + (w - text_w(s, px)) / 2, y + (h - 7 * px) / 2, s, c, px);
    }

    // Click button: true on the frame the trigger is pressed on it.
    bool button(float x, float y, float w, float h, const std::string& s, Col bg = Btn, bool enabled = true, Col fg = White) {
        id++;
        bool hov = enabled && hovering(x, y, w, h);
        rect(x, y, w, h, !enabled ? Dim : hov ? BtnHi : bg, 0.3f);
        float px = text_w(s) > w - 8 ? 1.5f : 2.0f;
        label_c(x, y, w, h, s, enabled ? fg : Grey, px);
        return hov && ptr.press;
    }

    // Hold-to-run button: true while the trigger stays down after being pressed on it, and the pointer stays on it.
    // Sliding off stops it for good, so wobbling back onto the button never restarts motion by surprise.
    bool hold(float x, float y, float w, float h, const std::string& s, bool enabled = true) {
        id++;
        bool hov = enabled && hovering(x, y, w, h);
        if (hov && ptr.press) active = id;
        if (active == id && !hov) active = -2;  // slid off: stays stopped until the trigger is pressed again
        bool on = enabled && active == id && ptr.down && hov;
        if (on) held_any = true;
        rect(x, y, w, h, !enabled ? Dim : on ? Amber : hov ? BtnHi : Btn, 0.3f);
        label_c(x, y, w, h, s, !enabled ? Grey : on ? Black : White);
        return on;
    }

    void light(float x, float y, const std::string& s, bool on, bool bad = false) {
        rect(x, y + 2, 10, 10, on ? (bad ? Danger : Ok) : Dim, 0.3f);
        label(x + 18, y, s, on ? White : Grey, 1.6f);
    }

    // Word-wrapped text; returns the y below it.
    float para(float x, float y, float w, const std::string& s, Col c = Grey, float px = 1.6f, size_t max_lines = 4) {
        std::vector<std::string> lines;
        gx::wrap(s, static_cast<size_t>(std::max(1.0f, w / (6 * px))), lines, max_lines);
        for (auto& l : lines) { label(x, y, l, c, px); y += 10 * px; }
        return y;
    }

    bool any_held() const { return held_any; }

private:
    Pointer ptr;
    int id = 0, active = -1;
    bool held_any = false;
};

}  // namespace ui
