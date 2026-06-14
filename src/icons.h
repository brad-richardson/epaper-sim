#pragma once
#include "TFT_eSPI.h"
#include "weather.h"

// ---------------------------------------------------------------------------
// icons — weather glyphs drawn with GFX primitives (no bitmaps). Each icon is
// centred at (cx, cy) and fits within radius r. Colors are Spectra 6 TFT_*.
// ---------------------------------------------------------------------------

// Draw the glyph for a coarse weather category.
void draw_weather_icon(EPaper *g, enum WxIcon icon, int cx, int cy, int r);
