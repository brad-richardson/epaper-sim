#pragma once
#include "TFT_eSPI.h"
#include "geometry.h"
#include <stdint.h>

// ---------------------------------------------------------------------------
// art_tile — a compact Game of Life sized for the dashboard's accent column.
// Reuses the GoL approach from the original art firmware but on its own small
// grid so it can live in a corner. State is one byte per cell, held by the
// caller (RTC memory) so it evolves across deep-sleep wakes.
// ---------------------------------------------------------------------------

#define ART_W 22
#define ART_H 42
#define ART_CELLS (ART_W * ART_H)

// Seed the grid pseudo-randomly from `seed` (deep-sleep safe, no RNG state).
void art_seed(uint8_t *cells, uint32_t seed);

// Advance one Game-of-Life generation (toroidal wrap).
void art_step(uint8_t *cells);

// Live-cell count (used to detect a dead/empty grid that should reseed).
int art_population(const uint8_t *cells);

// Cheap hash of the grid (used to detect a stalled/oscillating pattern).
uint32_t art_hash(const uint8_t *cells);

// Draw the grid scaled to fill `r`, live cells in `color`.
void art_draw(EPaper *g, const Rect &r, const uint8_t *cells, uint32_t color);
