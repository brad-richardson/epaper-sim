#include "widgets.h"
#include "icons.h"
#include "chart.h"
#include "clockface.h"
#include <stdio.h>

// Palette roles (functional color)
#define COL_TEXT   TFT_BLACK
#define COL_RULE   TFT_BLUE
#define COL_HOT    TFT_RED
#define COL_COLD   TFT_BLUE
#define COL_RAIN   TFT_BLUE
#define COL_MINUTE TFT_RED

// Draw an integer temperature followed by a small degree ring.
static void draw_temp(EPaper *g, int x, int y, int font, int value,
                      uint32_t color)
{
    char b[8];
    snprintf(b, sizeof b, "%d", value);
    g->setTextDatum(TL_DATUM);
    g->setTextColor(color);
    g->drawString(b, x, y, font);
    int w  = g->textWidth(b, font);
    int fh = g->fontHeight(font);
    int rr = fh / 9; if (rr < 2) rr = 2;
    g->drawCircle(x + w + rr + 3, y + rr + 2, rr, color);
}

static int iround(float f) { return (int)(f + (f < 0 ? -0.5f : 0.5f)); }

// ---------------------------------------------------------------------------
void widget_clock(EPaper *g, const Rect &r, int hour24, int minute)
{
    int cx = rect_cx(r), cy = rect_cy(r);
    int rad = (r.w < r.h ? r.w : r.h) / 2 - 4;

    g->drawCircle(cx, cy, rad, COL_TEXT);
    g->drawCircle(cx, cy, rad - 1, COL_TEXT);

    // Hour ticks (12/3/6/9 heavier)
    for (int i = 0; i < 12; i++) {
        int ox, oy, ix, iy;
        clock_tick_point(cx, cy, rad - 2, i, &ox, &oy);
        clock_tick_point(cx, cy, rad - (i % 3 == 0 ? 9 : 6), i, &ix, &iy);
        g->drawWideLine(ix, iy, ox, oy, i % 3 == 0 ? 2.5f : 1.5f,
                        COL_TEXT, TFT_WHITE);
    }

    // Hands
    int hx, hy, mx, my;
    clock_hand_tip(cx, cy, rad * 0.50f, clock_hour_angle(hour24, minute), &hx, &hy);
    clock_hand_tip(cx, cy, rad * 0.78f, clock_minute_angle(minute), &mx, &my);
    g->drawWideLine(cx, cy, hx, hy, 3.5f, COL_TEXT, TFT_WHITE);
    g->drawWideLine(cx, cy, mx, my, 2.5f, COL_MINUTE, TFT_WHITE);
    g->fillCircle(cx, cy, 3, COL_TEXT);
}

// ---------------------------------------------------------------------------
void widget_datehead(EPaper *g, const Rect &r, const char *weekday,
                     const char *monthday)
{
    // Font 6 is digits-only, so the weekday uses font 4 at 2x (full alphabet,
    // ~52px) and the month/day sits below in font 4.
    g->setTextDatum(TL_DATUM);
    g->setTextColor(COL_TEXT);
    g->setTextSize(2);
    g->drawString(weekday, r.x, r.y, 4);            // ~52px, letters render
    g->setTextSize(1);
    g->setTextColor(COL_RULE);
    g->drawString(monthday, r.x, r.y + 56, 4);      // ~26px
}

// ---------------------------------------------------------------------------
void widget_current(EPaper *g, const Rect &r, const WeatherModel &m,
                    bool stale, int as_of_hour, int as_of_min)
{
    // Big temperature, right-aligned block: temp on the left, icon on right.
    int temp = iround(m.current_temp);
    draw_temp(g, r.x, r.y, 8, temp, temp >= 75 ? COL_HOT : COL_TEXT);  // ~75px

    int icon_cx = r.x + r.w - 48;
    int icon_cy = r.y + 44;
    draw_weather_icon(g, m.current_icon, icon_cx, icon_cy, 38);

    // Description under the icon
    g->setTextDatum(MC_DATUM);
    g->setTextColor(COL_TEXT);
    g->drawString(weather_desc_for_code(m.current_code), icon_cx, icon_cy + 56, 2);

    // feels / wind / humidity line
    char line[64];
    snprintf(line, sizeof line, "feels %d   wind %d   hum %d%%",
             iround(m.apparent_temp), iround(m.wind_speed), m.humidity);
    g->setTextDatum(TL_DATUM);
    g->setTextColor(COL_TEXT);
    g->drawString(line, r.x, r.y + r.h - 22, 2);

    if (stale) {
        char s[32];
        snprintf(s, sizeof s, "as of %02d:%02d", as_of_hour, as_of_min);
        g->setTextDatum(TR_DATUM);
        g->setTextColor(COL_HOT);
        g->drawString(s, r.x + r.w, r.y + r.h - 22, 2);
    }
}

// ---------------------------------------------------------------------------
void widget_forecast(EPaper *g, const Rect &r, const WeatherModel &m)
{
    g->setTextDatum(TL_DATUM);
    g->setTextColor(COL_TEXT);
    g->drawString("5-DAY", r.x + 6, r.y + 2, 2);

    int top = r.y + 24;
    int rows = m.day_count;
    if (rows <= 0) return;
    int rh = (r.h - 28) / rows;

    for (int i = 0; i < rows; i++) {
        int ry = top + i * rh;
        int midy = ry + rh / 2;

        g->setTextDatum(ML_DATUM);
        g->setTextColor(COL_TEXT);
        g->drawString(m.days[i].label, r.x + 8, midy, 4);

        draw_weather_icon(g, m.days[i].icon, r.x + 86, midy, 13);

        char hilo[16];
        snprintf(hilo, sizeof hilo, "%d/%d",
                 iround(m.days[i].temp_max), iround(m.days[i].temp_min));
        g->setTextDatum(MR_DATUM);
        g->setTextColor(COL_TEXT);
        g->drawString(hilo, r.x + r.w - 6, midy, 4);

        if (i < rows - 1)
            g->drawFastHLine(r.x + 6, ry + rh, r.w - 12, TFT_WHITE);
    }
}

// ---------------------------------------------------------------------------
void widget_hourly(EPaper *g, const Rect &r, const WeatherModel &m)
{
    // Header + legend
    g->setTextDatum(TL_DATUM);
    g->setTextColor(COL_TEXT);
    g->drawString("NEXT 12 HOURS", r.x + 6, r.y + 2, 2);
    g->setTextDatum(TR_DATUM);
    g->setTextColor(COL_RAIN);
    g->drawString("rain%", r.x + r.w - 6, r.y + 2, 2);

    int n = m.hour_count;
    if (n <= 1) return;

    // Vertical bands
    int plot_top = r.y + 26;
    int axis_h   = 14;                 // hour labels row
    int plot_h   = r.h - 26 - axis_h;
    int line_h   = (int)(plot_h * 0.55f);   // temperature line band
    int bar_zone = plot_h - line_h;          // rain bars band
    int bar_base = plot_top + plot_h;        // bars grow upward from here

    int col_w = r.w / n;
    ChartScale sc = chart_temp_range(m.hours, n);

    // Rain bars + % + hour labels + temp dots/line
    int prev_x = 0, prev_y = 0;
    for (int i = 0; i < n; i++) {
        int cx = r.x + i * col_w + col_w / 2;

        // rain bar
        int bh = chart_precip_h(m.hours[i].precip_prob, bar_zone - 12);
        if (bh > 0)
            g->fillRect(cx - 4, bar_base - bh, 8, bh, COL_RAIN);
        if (m.hours[i].precip_prob >= 5) {
            char p[8];
            snprintf(p, sizeof p, "%d", m.hours[i].precip_prob);
            g->setTextDatum(BC_DATUM);
            g->setTextColor(COL_RAIN);
            g->drawString(p, cx, bar_base - bh - 1, 1);
        }

        // temp dot + connecting line
        int ty = chart_temp_y(m.hours[i].temp, sc, plot_top + 12, line_h);
        if (i > 0)
            g->drawWideLine(prev_x, prev_y, cx, ty, 2.0f, COL_TEXT, TFT_WHITE);
        g->fillCircle(cx, ty, 2, COL_TEXT);
        prev_x = cx; prev_y = ty;

        // temp value (every other hour to avoid crowding)
        if (i % 2 == 0) {
            char tb[8];
            snprintf(tb, sizeof tb, "%d", iround(m.hours[i].temp));
            g->setTextDatum(BC_DATUM);
            g->setTextColor(COL_TEXT);
            g->drawString(tb, cx, ty - 3, 1);
        }

        // hour axis label
        char hl[8];
        int h12 = m.hours[i].hour % 12; if (h12 == 0) h12 = 12;
        if (i == 0) snprintf(hl, sizeof hl, "Now");
        else        snprintf(hl, sizeof hl, "%d%c", h12,
                             m.hours[i].hour < 12 ? 'a' : 'p');
        g->setTextDatum(TC_DATUM);
        g->setTextColor(TFT_BLACK);
        if (i % 2 == 0)
            g->drawString(hl, cx, bar_base + 2, 1);
    }
}

// ---------------------------------------------------------------------------
void widget_weather_placeholder(EPaper *g, const Rect &r)
{
    g->setTextDatum(MC_DATUM);
    g->setTextColor(COL_TEXT);
    g->drawString("waiting for weather...", rect_cx(r), rect_cy(r), 4);
}
