#include "dashboard.h"
#include "widgets.h"
#include "art_tile.h"
#include "geometry.h"

#ifndef DISP_W
#define DISP_W 800
#endif
#ifndef DISP_H
#define DISP_H 480
#endif

#define BANNER_H 150

// Compute the fixed widget rectangles for the current display size.
struct DashLayout {
    Rect clock, date, current, forecast, hourly, art;
    int  banner_rule_y;
    int  div1_x, div2_x;
};

static DashLayout layout()
{
    DashLayout L;
    L.banner_rule_y = BANNER_H;

    L.clock   = { 8, 10, 130, BANNER_H - 24 };
    L.date    = { 150, 34, 260, 96 };
    L.current = { 420, 8, DISP_W - 420 - 10, BANNER_H - 16 };

    int body_top = BANNER_H + 6;
    int body_h   = DISP_H - body_top;
    int fc_w  = 196;
    int art_w = 176;
    L.div1_x = fc_w + 2;
    L.div2_x = DISP_W - art_w - 2;

    L.forecast = { 0, body_top, fc_w, body_h };
    L.hourly   = { L.div1_x + 4, body_top, L.div2_x - L.div1_x - 8, body_h };
    L.art      = { L.div2_x + 6, body_top, art_w - 8, body_h };
    return L;
}

void dashboard_render(EPaper *g, const DashInput &in)
{
    DashLayout L = layout();

    g->fillSprite(TFT_WHITE);

    // --- banner ---
    widget_clock(g, L.clock, in.hour24, in.minute);
    widget_datehead(g, L.date, in.weekday, in.monthday);

    if (in.wx && in.wx->valid) {
        widget_current(g, L.current, *in.wx, in.stale, in.as_of_hour, in.as_of_min);
    } else {
        g->setTextDatum(MC_DATUM);
        g->setTextColor(TFT_BLACK);
        g->drawString("--", rect_cx(L.current), rect_cy(L.current), 6);
    }

    // banner separator (blue rule)
    g->fillRect(0, L.banner_rule_y, DISP_W, 3, TFT_BLUE);

    // --- body ---
    if (in.wx && in.wx->valid) {
        widget_forecast(g, L.forecast, *in.wx);
        widget_hourly(g, L.hourly, *in.wx);
    } else {
        Rect span = { L.forecast.x, L.forecast.y,
                      L.div2_x - L.forecast.x, L.forecast.h };
        widget_weather_placeholder(g, span);
    }

    // column dividers (thin black — no gray on Spectra 6)
    int div_top = L.banner_rule_y + 12;
    int div_h   = DISP_H - div_top - 12;
    g->drawFastVLine(L.div1_x, div_top, div_h, TFT_BLACK);
    g->drawFastVLine(L.div2_x, div_top, div_h, TFT_BLACK);

    // --- art tile ---
    if (in.art_cells)
        art_draw(g, L.art, in.art_cells, TFT_GREEN);
}
