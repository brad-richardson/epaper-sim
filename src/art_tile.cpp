#include "art_tile.h"

static inline int art_idx(int x, int y) { return y * ART_W + x; }

void art_seed(uint8_t *cells, uint32_t seed)
{
    // xorshift32 — deterministic, no global RNG state needed across sleeps.
    uint32_t s = seed ? seed : 0xC0FFEEu;
    for (int i = 0; i < ART_CELLS; i++) {
        s ^= s << 13; s ^= s >> 17; s ^= s << 5;
        cells[i] = (s & 7) == 0 ? 1 : 0;   // ~1/8 alive
    }
}

static int neighbours(const uint8_t *c, int x, int y)
{
    int n = 0;
    for (int dy = -1; dy <= 1; dy++)
        for (int dx = -1; dx <= 1; dx++) {
            if (dx == 0 && dy == 0) continue;
            int nx = (x + dx + ART_W) % ART_W;
            int ny = (y + dy + ART_H) % ART_H;
            n += c[art_idx(nx, ny)];
        }
    return n;
}

void art_step(uint8_t *cells)
{
    static uint8_t next[ART_CELLS];
    for (int y = 0; y < ART_H; y++)
        for (int x = 0; x < ART_W; x++) {
            int n = neighbours(cells, x, y);
            uint8_t alive = cells[art_idx(x, y)];
            next[art_idx(x, y)] = (alive && (n == 2 || n == 3)) || (!alive && n == 3);
        }
    for (int i = 0; i < ART_CELLS; i++) cells[i] = next[i];
}

int art_population(const uint8_t *cells)
{
    int p = 0;
    for (int i = 0; i < ART_CELLS; i++) p += cells[i] ? 1 : 0;
    return p;
}

uint32_t art_hash(const uint8_t *cells)
{
    uint32_t h = 2166136261u;            // FNV-1a
    for (int i = 0; i < ART_CELLS; i++) {
        h ^= cells[i];
        h *= 16777619u;
    }
    return h;
}

void art_draw(EPaper *g, const Rect &r, const uint8_t *cells, uint32_t color)
{
    for (int cy = 0; cy < ART_H; cy++) {
        for (int cx = 0; cx < ART_W; cx++) {
            if (!cells[art_idx(cx, cy)]) continue;
            int x0 = r.x + (cx * r.w) / ART_W;
            int x1 = r.x + ((cx + 1) * r.w) / ART_W;
            int y0 = r.y + (cy * r.h) / ART_H;
            int y1 = r.y + ((cy + 1) * r.h) / ART_H;
            g->fillRect(x0, y0, x1 - x0, y1 - y0, color);
        }
    }
}
