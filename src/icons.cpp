#include "icons.h"
#include <math.h>

// --- Large-icon cloud (top bar): soft blobby silhouette with a thin outline.
static void cloud_silhouette(EPaper *g, int cx, int cy, int r, uint32_t color)
{
    int big = (int)(r * 0.55f);
    int sm  = (int)(r * 0.40f);
    int baseY = cy + (int)(r * 0.35f);
    g->fillCircle(cx - big, baseY - sm, sm, color);
    g->fillCircle(cx + big, baseY - sm, sm, color);
    g->fillCircle(cx, cy - (int)(r * 0.15f), big, color);
    g->fillRect(cx - big, baseY - sm, 2 * big, sm + 2, color);
}

static void draw_cloud_blobby(EPaper *g, int cx, int cy, int r)
{
    cloud_silhouette(g, cx, cy, r, TFT_BLACK);          // outline
    cloud_silhouette(g, cx, cy, r - 3, TFT_WHITE);      // fill
}

// --- Small-icon cloud (forecast): flat-bottomed white body, uniform outline.
static void draw_cloud_outline(EPaper *g, int cx, int cy, int r)
{
    int base = cy + (int)(r * 0.30f);          // flat bottom line
    int rT = (int)(r * 0.52f);                 // top centre lobe
    int rL = (int)(r * 0.34f);                 // left lobe
    int rR = (int)(r * 0.40f);                 // right lobe
    int tx = cx + (int)(r * 0.02f), ty = base - (int)(r * 0.22f);
    int lx = cx - (int)(r * 0.48f), ly = base - rL + 2;
    int rx = cx + (int)(r * 0.50f), ry = base - rR + 2;

    int left  = lx - rL - 1;
    int right = rx + rR + 1;

    // Black silhouette (outline layer): lobes +1px and a base band.
    g->fillCircle(tx, ty, rT + 1, TFT_BLACK);
    g->fillCircle(lx, ly, rL + 1, TFT_BLACK);
    g->fillCircle(rx, ry, rR + 1, TFT_BLACK);
    g->fillRect(left, base - 3, right - left, 4, TFT_BLACK);

    // White interior (inset by ~2px overall) carves out the body.
    g->fillCircle(tx, ty, rT - 1, TFT_WHITE);
    g->fillCircle(lx, ly, rL - 1, TFT_WHITE);
    g->fillCircle(rx, ry, rR - 1, TFT_WHITE);

    // Flatten the bottom: erase anything below the base, draw a crisp edge.
    g->fillRect(left - 2, base, (right - left) + 4, r, TFT_WHITE);
    g->drawFastHLine(left, base - 1, right - left, TFT_BLACK);
    g->drawFastHLine(left, base,     right - left, TFT_BLACK);
}

// Dispatch by size: large icons (top bar, r>=24) use the blobby style; small
// icons (forecast) use the crisp flat-bottomed outline.
static void draw_cloud(EPaper *g, int cx, int cy, int r)
{
    if (r >= 24) draw_cloud_blobby(g, cx, cy, r);
    else         draw_cloud_outline(g, cx, cy, r);
}

static void draw_sun(EPaper *g, int cx, int cy, int r)
{
    int rr = (int)(r * 0.55f);
    for (int i = 0; i < 8; i++) {
        float a = i * 45.0f * 3.14159265f / 180.0f;
        int x0 = cx + (int)((rr + 2) * cosf(a));
        int y0 = cy + (int)((rr + 2) * sinf(a));
        int x1 = cx + (int)((r) * cosf(a));
        int y1 = cy + (int)((r) * sinf(a));
        g->drawWideLine(x0, y0, x1, y1, 2.0f, TFT_YELLOW, TFT_WHITE);
    }
    g->fillCircle(cx, cy, rr, TFT_YELLOW);
}

static void draw_raindrops(EPaper *g, int cx, int cy, int r, uint32_t color)
{
    int y = cy + (int)(r * 0.55f);
    for (int i = -1; i <= 1; i++) {
        int x = cx + i * (int)(r * 0.45f);
        g->drawWideLine(x, y, x - 2, y + (int)(r * 0.40f), 2.0f, color, TFT_WHITE);
    }
}

static void draw_snowflakes(EPaper *g, int cx, int cy, int r)
{
    int y = cy + (int)(r * 0.6f);
    for (int i = -1; i <= 1; i++) {
        int x = cx + i * (int)(r * 0.45f);
        g->drawWideLine(x - 3, y, x + 3, y, 1.5f, TFT_BLUE, TFT_WHITE);
        g->drawWideLine(x, y - 3, x, y + 3, 1.5f, TFT_BLUE, TFT_WHITE);
    }
}

static void draw_bolt(EPaper *g, int cx, int cy, int r)
{
    int y = cy + (int)(r * 0.35f);
    g->drawWideLine(cx + 3, y, cx - 3, y + (int)(r * 0.4f), 3.0f, TFT_YELLOW, TFT_WHITE);
    g->drawWideLine(cx - 3, y + (int)(r * 0.2f), cx + 4, y + (int)(r * 0.25f),
                    3.0f, TFT_YELLOW, TFT_WHITE);
}

void draw_weather_icon(EPaper *g, enum WxIcon icon, int cx, int cy, int r)
{
    switch (icon) {
        case WX_CLEAR:
            draw_sun(g, cx, cy, r);
            break;
        case WX_PARTLY:
            draw_sun(g, cx - (int)(r * 0.35f), cy - (int)(r * 0.35f), (int)(r * 0.7f));
            draw_cloud(g, cx + (int)(r * 0.2f), cy + (int)(r * 0.15f), (int)(r * 0.85f));
            break;
        case WX_CLOUDY:
            draw_cloud(g, cx, cy, r);
            break;
        case WX_FOG:
            for (int i = 0; i < 4; i++)
                g->drawWideLine(cx - r, cy - r / 2 + i * (r / 2),
                                cx + r, cy - r / 2 + i * (r / 2),
                                2.0f, TFT_BLACK, TFT_WHITE);
            break;
        case WX_DRIZZLE:
            draw_cloud(g, cx, cy - (int)(r * 0.2f), r);
            draw_raindrops(g, cx, cy, (int)(r * 0.8f), TFT_BLUE);
            break;
        case WX_RAIN:
            draw_cloud(g, cx, cy - (int)(r * 0.2f), r);
            draw_raindrops(g, cx, cy, r, TFT_BLUE);
            break;
        case WX_SNOW:
            draw_cloud(g, cx, cy - (int)(r * 0.2f), r);
            draw_snowflakes(g, cx, cy, r);
            break;
        case WX_THUNDER:
            draw_cloud(g, cx, cy - (int)(r * 0.2f), r);
            draw_bolt(g, cx, cy, r);
            break;
        default:
            g->setTextDatum(MC_DATUM);
            g->setTextColor(TFT_BLACK);
            g->drawString("?", cx, cy, 4);
            break;
    }
}
