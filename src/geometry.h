#pragma once

// Simple integer rectangle used to give each widget its own region of the
// screen. (x, y) is the top-left corner.
struct Rect {
    int x, y, w, h;
};

static inline int rect_cx(const Rect &r) { return r.x + r.w / 2; }
static inline int rect_cy(const Rect &r) { return r.y + r.h / 2; }
