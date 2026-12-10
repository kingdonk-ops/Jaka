// A small immediate-mode UI for a floating window in VR, styled like the JAKA Weld app (dark Material theme, Roboto,
// rounded cards and buttons). Panel coordinates are millimetres, origin top-left, x right, y down.
//
// It only produces one vertex batch and does hit-testing, so it is unit-tested on a PC; ui_gl.hpp draws it. Every
// primitive is a quad with a mode the shader understands: a rounded rectangle (filled or outlined, edges
// anti-aliased from its distance function) or a glyph (sampled from a signed-distance-field font atlas), so text
// and corners stay sharp at any viewing distance.
#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <string>
#include <unordered_map>
#include <vector>

namespace ui {

struct RGBA { float r, g, b, a; };

enum Col { Bg, Panel, Card, Btn, BtnHi, Border, Amber, Ok, Danger, Blue, White, Grey, Black, Dim, Field, kCols };
inline RGBA color(Col c) {
    static const uint32_t hex[kCols] = {0x121518, 0x1E2329, 0x1A1F24, 0x2B323A, 0x36404A, 0x3C444D, 0xFFB300, 0x43A047,
                                        0xD32F2F, 0x1E88E5, 0xECEFF1, 0x98A2AB, 0x111315, 0x22272D, 0x0D0F11};
    uint32_t h = hex[c];
    return {((h >> 16) & 255) / 255.f, ((h >> 8) & 255) / 255.f, (h & 255) / 255.f, c == Bg ? 0.97f : 1.f};
}
inline RGBA mix(RGBA a, RGBA b, float t) { return {a.r + (b.r - a.r) * t, a.g + (b.g - a.g) * t, a.b + (b.b - a.b) * t, a.a + (b.a - a.a) * t}; }

// ---------------- font (atlas made by tools/make_ui_font.py) ----------------

struct Glyph { float x, y, w, h, xo, yo, adv; };

struct Font {
    int W = 0, H = 0;
    float em = 48, spread = 6, asc = 45, desc = 12;
    std::unordered_map<uint32_t, Glyph> g[2];  // regular, semibold
    std::vector<uint8_t> pix;

    bool load(const uint8_t* d, size_t n) {
        auto u32 = [&](size_t o) { uint32_t v; std::memcpy(&v, d + o, 4); return v; };
        auto f32 = [&](size_t o) { float v; std::memcpy(&v, d + o, 4); return v; };
        if (n < 32 || std::memcmp(d, "SDF1", 4) != 0) return false;
        W = static_cast<int>(u32(4)); H = static_cast<int>(u32(8));
        em = f32(12); spread = f32(16); asc = f32(20); desc = f32(24);
        uint32_t cnt = u32(28);
        size_t o = 32, need = o + static_cast<size_t>(cnt) * 36 + static_cast<size_t>(W) * H;
        if (W <= 0 || H <= 0 || cnt > 4096 || n < need) return false;
        for (uint32_t i = 0; i < cnt; i++, o += 36) {
            uint32_t cp = u32(o), w = u32(o + 4);
            if (w > 1) return false;
            g[w][cp] = {f32(o + 8), f32(o + 12), f32(o + 16), f32(o + 20), f32(o + 24), f32(o + 28), f32(o + 32)};
        }
        pix.assign(d + o, d + o + static_cast<size_t>(W) * H);
        return true;
    }
    const Glyph* find(uint32_t cp, bool bold) const {
        auto& m = g[bold ? 1 : 0];
        auto it = m.find(cp);
        if (it == m.end()) it = m.find('?');
        return it == m.end() ? nullptr : &it->second;
    }
};

inline uint32_t next_cp(const std::string& s, size_t& i) {  // UTF-8
    auto c = static_cast<unsigned char>(s[i++]);
    if (c < 0x80) return c;
    int n = c >= 0xF0 ? 3 : c >= 0xE0 ? 2 : 1;
    uint32_t cp = c & (0x3F >> n);
    for (int k = 0; k < n && i < s.size(); k++) cp = (cp << 6) | (static_cast<unsigned char>(s[i++]) & 0x3F);
    return cp;
}

struct Pointer {
    bool valid = false;   // ray hits the panel's plane
    float x = 0, y = 0;   // panel mm
    bool press = false, down = false;  // trigger went down this frame / is down
};

// Vertex: x y z, u v, r g b a, p0 p1 p2 p3 (13 floats).
// p3 = 0: rounded rect, (u,v) = mm from its centre, p0 p1 = half size, p2 = corner radius
// p3 = 1: glyph, (u,v) = atlas uv, p2 = weight bias
// p3 >= 2: rounded-rect outline of width p3 - 2 mm
constexpr int kVertFloats = 13;

class Ui {
public:
    float W = 640, H = 500;
    const Font* font = nullptr;
    std::vector<float> verts;

    static constexpr float kBody = 15, kSmall = 12.5f, kTitle = 19;

    void begin(const Pointer& p) {
        ptr = p;
        verts.clear();
        id = 0;
        if (!ptr.down) active = -1;
        held_any = false;
    }

    bool hovering(float x, float y, float w, float h) const {
        return ptr.valid && ptr.x >= x && ptr.x <= x + w && ptr.y >= y && ptr.y <= y + h;
    }
    bool pointer_on_panel() const { return hovering(0, 0, W, H); }
    bool any_held() const { return held_any; }

    // ---- primitives ----
    void rrect(float x, float y, float w, float h, float r, RGBA c) { shape(x, y, w, h, r, c, 0); }
    void rect(float x, float y, float w, float h, Col c, float r = 0) { rrect(x, y, w, h, r, color(c)); }
    void outline(float x, float y, float w, float h, float r, float bw, RGBA c) { shape(x, y, w, h, r, c, 2 + bw); }

    float text_w(const std::string& s, float size = kBody, bool bold = false) const {
        float k = size / (font ? font->em : 48), w = 0;
        for (size_t i = 0; i < s.size();) {
            uint32_t cp = next_cp(s, i);
            const Glyph* g = font ? font->find(cp, bold) : nullptr;
            w += g ? g->adv * k : size * 0.55f;
        }
        return w;
    }
    // Text with its top at y (the line box: ascender to descender).
    float label(float x, float y, const std::string& s, Col c = White, float size = kBody, bool bold = false) {
        return text(x, y + ascent(size), s, color(c), size, bold);
    }
    float text(float x, float baseline, const std::string& s, RGBA c, float size, bool bold) {
        if (!font) return x + text_w(s, size, bold);
        float k = size / font->em;
        for (size_t i = 0; i < s.size();) {
            const Glyph* g = font->find(next_cp(s, i), bold);
            if (!g) continue;
            if (g->w > 0) {
                float x0 = x + g->xo * k, y0 = baseline + g->yo * k, x1 = x0 + g->w * k, y1 = y0 + g->h * k;
                float u0 = g->x / font->W, v0 = g->y / font->H, u1 = (g->x + g->w) / font->W, v1 = (g->y + g->h) / font->H;
                quad(x0, y0, x1, y1, u0, v0, u1, v1, c, {0, 0, bold ? 0.02f : 0.f, 1});
            }
            x += g->adv * k;
        }
        return x;
    }
    float ascent(float size) const { return size * (font ? font->asc / font->em : 0.93f); }
    float line_h(float size) const { return size * 1.3f; }
    // Centred in the box, by cap height.
    void label_c(float x, float y, float w, float h, const std::string& s, Col c, float size = kBody, bool bold = false) {
        text(x + (w - text_w(s, size, bold)) / 2, y + h / 2 + size * 0.36f, s, color(c), size, bold);
    }
    void label_r(float right, float y, const std::string& s, Col c, float size = kBody, bool bold = false) {
        label(right - text_w(s, size, bold), y, s, c, size, bold);
    }

    // Word-wrapped text; returns the y below it.
    float para(float x, float y, float w, const std::string& s, Col c = Grey, float size = kBody, size_t max_lines = 4) {
        std::string line, word;
        size_t lines = 0;
        auto flush = [&] {
            if (lines < max_lines && !line.empty()) { label(x, y, line, c, size); y += line_h(size); lines++; }
            line.clear();
        };
        for (size_t i = 0; i <= s.size(); i++) {
            char ch = i < s.size() ? s[i] : ' ';
            if (ch != ' ' && ch != '\n') { word += ch; continue; }
            if (!word.empty()) {
                std::string t = line.empty() ? word : line + " " + word;
                if (text_w(t, size) > w && !line.empty()) { flush(); line = word; }
                else line = t;
                word.clear();
            }
            if (ch == '\n') flush();
        }
        flush();
        return y;
    }

    // ---- widgets ----
    void card(float x, float y, float w, float h, const std::string& title = "") {
        rrect(x, y, w, h, 12, color(Panel));
        outline(x, y, w, h, 12, 1, color(Border));
        if (!title.empty()) label(x + 16, y + 12, title, Amber, kSmall, true);
    }

    // Click button: true on the frame the trigger is pressed on it.
    bool button(float x, float y, float w, float h, const std::string& s, Col bg = Btn, bool enabled = true, Col fg = White, float size = kBody) {
        id++;
        bool hov = enabled && hovering(x, y, w, h);
        bool pressed = hov && ptr.down;
        RGBA c = !enabled ? color(Dim) : color(bg == Btn && hov ? BtnHi : bg);
        if (enabled && bg != Btn && hov) c = mix(c, {1, 1, 1, 1}, 0.14f);
        if (pressed) c = mix(c, {0, 0, 0, 1}, 0.18f);
        rrect(x, y, w, h, 10, c);
        if (bg == Btn || !enabled) outline(x, y, w, h, 10, 1, color(hov ? Grey : Border));
        if (size > 0 && text_w(s, size, true) > w - 14) size = std::max(10.f, size * (w - 14) / text_w(s, size, true));
        label_c(x, y, w, h, s, enabled ? fg : Grey, size, true);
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
        rrect(x, y, w, h, 10, color(!enabled ? Dim : on ? Amber : hov ? BtnHi : Btn));
        if (!on) outline(x, y, w, h, 10, 1, color(hov ? Grey : Border));
        label_c(x, y, w, h, s, !enabled ? Grey : on ? Black : White, kBody + 2, true);
        return on;
    }

    // Segmented control (like the tab rows in the Weld app). Returns the chosen index.
    int segmented(float x, float y, float w, float h, const std::vector<std::string>& items, int sel, bool enabled = true) {
        rrect(x, y, w, h, 11, color(Field));
        outline(x, y, w, h, 11, 1, color(Border));
        float iw = (w - 8) / items.size();
        for (size_t i = 0; i < items.size(); i++) {
            float bx = x + 4 + i * iw;
            id++;
            bool hov = enabled && hovering(bx, y + 4, iw, h - 8), on = static_cast<int>(i) == sel;
            if (on) rrect(bx, y + 4, iw, h - 8, 8, color(Amber));
            else if (hov) rrect(bx, y + 4, iw, h - 8, 8, color(BtnHi));
            label_c(bx, y + 4, iw, h - 8, items[i], on ? Black : enabled ? White : Grey, kBody, true);
            if (hov && ptr.press) sel = static_cast<int>(i);
        }
        return sel;
    }

    // On/off switch with a label to its left.
    bool toggle(float x, float y, float w, const std::string& s, bool v) {
        id++;
        bool hov = hovering(x, y, w, 36);
        if (hov) rrect(x - 6, y, w + 12, 36, 8, color(BtnHi));
        text(x, y + 18 + kBody * 0.36f, s, color(White), kBody, false);
        float tx = x + w - 52;
        rrect(tx, y + 7, 52, 22, 11, color(v ? Ok : Border));
        float kx = v ? tx + 32 : tx + 2;
        rrect(kx, y + 9, 18, 18, 9, color(White));
        return hov && ptr.press ? !v : v;
    }

    // Status light: a round dot and a label.
    void light(float x, float y, const std::string& s, bool on, bool bad = false) {
        RGBA c = color(on ? (bad ? Danger : Ok) : Border);
        rrect(x, y + 4, 12, 12, 6, c);
        if (on) outline(x - 3, y + 1, 18, 18, 9, 1.5f, {c.r, c.g, c.b, 0.45f});
        text(x + 22, y + 10 + (kSmall + 1) * 0.36f, s, color(on ? White : Grey), kSmall + 1, false);
    }

    // Rounded pill with text, e.g. a status chip. Returns its width.
    float chip(float x, float y, const std::string& s, Col bg, Col fg = White, float h = 28) {
        float w = text_w(s, kSmall, true) + 26;
        rrect(x, y, w, h, h / 2, color(bg));
        label_c(x, y, w, h, s, fg, kSmall, true);
        return w;
    }

private:
    Pointer ptr;
    int id = 0, active = -1;
    bool held_any = false;

    void quad(float x0, float y0, float x1, float y1, float u0, float v0, float u1, float v1, RGBA c, std::array<float, 4> p) {
        // panel y is down; the mesh is y-up (world), so y is negated here
        float q[4][5] = {{x0, -y1, 0, u0, v1}, {x1, -y1, 0, u1, v1}, {x1, -y0, 0, u1, v0}, {x0, -y0, 0, u0, v0}};
        static const int idx[6] = {0, 1, 2, 0, 2, 3};
        for (int i : idx) {
            verts.insert(verts.end(), q[i], q[i] + 5);
            verts.insert(verts.end(), {c.r, c.g, c.b, c.a, p[0], p[1], p[2], p[3]});
        }
    }
    void shape(float x, float y, float w, float h, float r, RGBA c, float mode) {
        const float e = 1.5f;  // room for the anti-aliased edge
        float hw = w / 2, hh = h / 2;
        r = std::min(r, std::min(hw, hh));
        quad(x - e, y - e, x + w + e, y + h + e, -hw - e, hh + e, hw + e, -hh - e, c, {hw, hh, r, mode});
    }
};

}  // namespace ui
