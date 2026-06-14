# E-Paper Weather Dashboard — Design

**Date:** 2026-06-14
**Target hardware:** Seeed reTerminal E1002 (ESP32-S3), 800×480 Spectra 6 (6-color) ePaper
**Build system:** PlatformIO / Arduino, Seeed_GFX driver
**Status:** Approved design, ready for implementation planning

---

## 1. Overview

Pivot the device from the generative-art simulations (sandpile / Game of Life) to a
**lightly-connected weather dashboard** for a desk or office wall. The device wakes on a
timer, pulls weather once over WiFi, renders a static dashboard, and returns to deep sleep.

The existing simulations are **retained** — the sandpile/GoL code becomes the source for a
small generative-art accent tile on the dashboard, and the `sandpile` / `gol` build envs
remain so the device can still run as a pure art piece if desired.

### Goals
- Glanceable weather at a desk distance: current conditions, multi-day forecast, hourly trend.
- A characterful analog clock + prominent date.
- Reuse the existing renderer/framebuffer and simulation code where it earns its place.
- Respect the medium: minimize color refreshes, tolerate occasional WiFi failure.

### Non-goals (YAGNI)
- No interactivity / touch / buttons.
- No multi-screen navigation — one fixed dashboard layout.
- No calendar/agenda, stocks, or home-automation integrations (can be added later).
- No on-device configuration UI — config lives in a gitignored header.

---

## 2. Layout

**Layout B — Top banner**, on the 800×480 landscape panel.

```
┌──────────────────────────────────────────────────────────────┐
│  (◴ clock)  Saturday        │            72°  ☀               │   BANNER
│             June 14         │     feels 70° · wind 5 · 44%     │
├──────────────┬──────────────────────────────┬────────────────┤
│   5-DAY      │        NEXT 12 HOURS          │                │
│   FORECAST   │   (temp line + rain bars)     │   ART TILE     │   BODY
│              │                               │                │
└──────────────┴──────────────────────────────┴────────────────┘
```

- **Banner (full width, top ~33%):** analog clock face on the left, big day-of-week +
  date next to it, current conditions right-aligned (large temp, icon, feels-like / wind /
  humidity). Banner separated from body by a blue rule.
- **Body, three columns:**
  - **5-day forecast** (left): day, icon, hi/lo per row.
  - **Next 12 hours** (center, widest): Apple-style chart — temperature line with per-hour
    values, blue rain-chance bars with % labels, hour axis, inline legend (`— °F / ▮ rain`).
  - **Art tile** (right, narrow): generative sandpile/GoL accent.

### Visual style: "Functional color"
Spectra 6 has six flat colors (no blending). Color is used **semantically**, otherwise
black on white:
- **Red** — heat / high temps / the clock minute hand.
- **Blue** — cold, rain bars, low temps, banner rule.
- **Green** — art tile accent / "good" states.
- **Black/white** — all text, structure, temp line, hour hand.

---

## 3. Components

The dashboard is built from independent **widget renderers**, each drawing into a defined
rectangle of the framebuffer. Each widget knows only its bounding box + its slice of the
weather model; none reach into global state. This mirrors the existing renderer's "draw into
a packed buffer" approach and keeps widgets testable in isolation.

| Unit | Responsibility | Depends on |
|------|----------------|------------|
| `config.h` (gitignored) | WiFi SSID/password, latitude/longitude, timezone, units | — |
| `net` | Connect WiFi, GET Open-Meteo, hand back raw JSON; report success/failure | WiFi, config |
| `weather` (model + parse) | Parse Open-Meteo JSON into a `WeatherModel` struct | net output |
| `widget_clock` | Analog clock face (ticks, hour + minute hands) from current time | time |
| `widget_datehead` | Day-of-week + date text | time |
| `widget_current` | Current conditions block (temp, icon, feels/wind/humidity) | WeatherModel |
| `widget_forecast` | 5-day rows (day, icon, hi/lo) | WeatherModel |
| `widget_hourly` | Temp line + rain bars + axis + legend | WeatherModel |
| `widget_art` | Renders N steps of sandpile or GoL into the art rect | existing sim code |
| `icons` | Weather glyphs (sun, cloud, rain, etc.) as small bitmaps | — |
| `dashboard` | Owns layout rects, calls each widget, pushes framebuffer to panel | all widgets |
| `main` | Deep-sleep lifecycle, time keeping, refresh cadence, failure handling | dashboard, net |

New PlatformIO env: **`env:dashboard`** (alongside existing `gol` / `sandpile`), selected by
a `-DSIM_DASHBOARD` build flag.

---

## 4. Data flow & lifecycle

```
wake (timer)
  → keep time (RTC + periodic NTP resync)
  → if due for weather refresh:
        WiFi connect → GET Open-Meteo → parse → store WeatherModel in RTC memory
        on failure: keep last-good model, set a "stale" flag
  → advance art tile a few steps (state persisted in RTC, like current sims)
  → render all widgets into framebuffer
  → panel.update()  (full Spectra 6 refresh)
  → compute next wake; deep sleep
```

### Weather source
**Open-Meteo** (`api.open-meteo.com/v1/forecast`) — free, no API key. One request returns
`current`, `hourly`, and `daily` blocks, covering all three weather widgets. Parsed with
ArduinoJson (streamed/filtered to fit SRAM).

### Time
- NTP sync on the first weather refresh of the day (or when RTC drift is suspected).
- Time-of-day held across deep sleep using the ESP32 RTC.
- Day/night determined from sunrise/sunset in the Open-Meteo `daily` block to drive cadence.

### Refresh cadence
- **Daytime:** wake every **5 minutes** so the analog clock stays believable. The clock and
  art tile redraw each wake; **weather is re-fetched less often** (e.g. every ~30 min) to
  limit network use — most 5-min wakes are a cheap re-render from cached data.
- **Night / quiet hours:** longer sleep (e.g. 30–60 min) to save the panel and battery.
- A full Spectra 6 refresh happens each redraw (the panel has no partial-color mode); cadence
  is the main lever on panel longevity, hence the day/night split.

> **Open trade-off for planning:** even at 5-min daytime wakes, that's ~180 color refreshes/day.
> The plan should make the daytime interval a single tunable constant and document the
> longevity/freshness trade so it's easy to dial back (e.g. to 10 min) after seeing it run.

### Failure handling
- **WiFi/API failure:** render from last-good `WeatherModel`; show a small "stale since HH:MM"
  marker in the status area. Never block the lifecycle on the network.
- **First-ever boot with no data:** render clock + date + a "waiting for weather…" placeholder
  in the weather tiles.
- **Malformed JSON:** treat as a fetch failure (keep last-good, mark stale).

---

## 5. Reuse of existing code

- **Framebuffer + packing + `EPaper` push** — reused as-is from `main.cpp` / renderer.
- **Spectra 6 color constants** — reused from `renderer.h`.
- **Art tile** — wraps the existing `sandpile` / `gol` step + render, but targets the art
  rect instead of the full screen (the renderers already scale a grid to an arbitrary target;
  the art widget supplies the art rect's dimensions). RTC persistence pattern (grid + frame
  counter + staleness ring buffer) is reused.
- **Deep-sleep + RTC_DATA_ATTR lifecycle** — extended, not rewritten.

The existing `gol` and `sandpile` envs stay buildable and unchanged.

---

## 6. Testing strategy

- **Pure logic, host-testable (no hardware):**
  - Open-Meteo JSON → `WeatherModel` parsing (fixture JSON files → expected struct values).
  - Hourly chart scaling math (temps/precip → pixel coordinates within a rect).
  - Forecast/units formatting (°F/°C, rounding, "feels like").
  - Cadence/day-night decision logic (given time + sunrise/sunset → next sleep duration).
  - Clock hand-angle math (time → hour/minute hand degrees).
- **On-device smoke tests:** each widget rendered against a fixed mock `WeatherModel` to a
  known framebuffer, verified visually on the panel.
- **Failure paths:** simulate WiFi-down and malformed-JSON with injected fixtures; assert
  last-good render + stale marker.

Logic units take plain structs (not live WiFi/panel handles) so they run under a host build.

---

## 7. Configuration (`config.h`, gitignored)

```cpp
#define WIFI_SSID      "..."
#define WIFI_PASSWORD  "..."
#define LATITUDE        47.61f
#define LONGITUDE      -122.33f
#define TIMEZONE       "America/Los_Angeles"
#define UNITS_FAHRENHEIT 1
#define WEATHER_REFRESH_MIN 30   // weather fetch interval
#define DAY_WAKE_MIN         5   // daytime re-render interval
#define NIGHT_WAKE_MIN      45   // night re-render interval
```

A committed `config.example.h` documents the fields; `config.h` is added to `.gitignore`.

---

## 8. Open questions deferred to implementation

- Exact ArduinoJson filtering to keep the Open-Meteo response within SRAM.
- Final pixel geometry of each rect (banner height, column widths) — tuned on real hardware.
- Whether the art tile uses sandpile or GoL by default (build-flag or config selectable).
- Icon set scope (how many distinct weather glyphs to draw).
```
