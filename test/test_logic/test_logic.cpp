#include <unity.h>
#include <string.h>
#include "chart.h"
#include "cadence.h"
#include "clockface.h"
#include "weather.h"

// ---------------------------------------------------------------------------
// chart.h
// ---------------------------------------------------------------------------
void test_chart_temp_range_padding(void)
{
    WxHour h[3] = { {0, 60.0f, 0}, {1, 70.0f, 0}, {2, 65.0f, 0} };
    ChartScale s = chart_temp_range(h, 3);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 59.0f, s.tmin);   // 60 - 1
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 71.0f, s.tmax);   // 70 + 1
}

void test_chart_temp_y_inverts(void)
{
    ChartScale s = { 50.0f, 70.0f };
    int y_hot  = chart_temp_y(70.0f, s, 0, 100);
    int y_cold = chart_temp_y(50.0f, s, 0, 100);
    TEST_ASSERT_TRUE(y_hot < y_cold);                 // hotter = higher = smaller y
    TEST_ASSERT_EQUAL_INT(0, y_hot);
    TEST_ASSERT_EQUAL_INT(99, y_cold);
}

void test_chart_precip_h(void)
{
    TEST_ASSERT_EQUAL_INT(0,  chart_precip_h(0, 50));
    TEST_ASSERT_EQUAL_INT(25, chart_precip_h(50, 50));
    TEST_ASSERT_EQUAL_INT(50, chart_precip_h(100, 50));
    TEST_ASSERT_EQUAL_INT(50, chart_precip_h(150, 50));  // clamp high
    TEST_ASSERT_EQUAL_INT(0,  chart_precip_h(-10, 50));  // clamp low
}

// ---------------------------------------------------------------------------
// cadence.h
// ---------------------------------------------------------------------------
void test_is_daytime(void)
{
    TEST_ASSERT_TRUE(is_daytime(12 * 60, 6 * 60, 20 * 60));   // noon
    TEST_ASSERT_FALSE(is_daytime(3 * 60, 6 * 60, 20 * 60));   // pre-dawn
    TEST_ASSERT_FALSE(is_daytime(22 * 60, 6 * 60, 20 * 60));  // night
    TEST_ASSERT_TRUE(is_daytime(12 * 60, 0, 0));              // invalid → day
}

void test_next_wake_minutes(void)
{
    TEST_ASSERT_EQUAL_INT(5,  next_wake_minutes(true, 5, 45));
    TEST_ASSERT_EQUAL_INT(45, next_wake_minutes(false, 5, 45));
    TEST_ASSERT_EQUAL_INT(1,  next_wake_minutes(true, 0, 45));  // floor at 1
}

void test_weather_due(void)
{
    TEST_ASSERT_TRUE(weather_due(1000, 0, 30));          // never fetched
    TEST_ASSERT_TRUE(weather_due(0, 1000, 30));          // no clock
    TEST_ASSERT_FALSE(weather_due(1000 + 10 * 60, 1000, 30));   // 10 min < 30
    TEST_ASSERT_TRUE(weather_due(1000 + 31 * 60, 1000, 30));    // 31 min > 30
}

// ---------------------------------------------------------------------------
// clockface.h
// ---------------------------------------------------------------------------
void test_clock_angles(void)
{
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 90.0f,  clock_hour_angle(3, 0));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 180.0f, clock_hour_angle(6, 0));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 90.0f,  clock_minute_angle(15));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 15.0f,  clock_hour_angle(12, 30)); // half past 12
}

void test_clock_hand_tip_points_up_at_zero(void)
{
    int x, y;
    clock_hand_tip(100, 100, 50, 0.0f, &x, &y);
    TEST_ASSERT_EQUAL_INT(100, x);   // straight up: same x
    TEST_ASSERT_EQUAL_INT(50, y);    // y above centre
}

// ---------------------------------------------------------------------------
// weather.cpp — parsing + code mapping
// ---------------------------------------------------------------------------
static const char *kSampleJson =
"{"
"\"utc_offset_seconds\":-25200,"
"\"current\":{\"time\":1718380800,\"temperature_2m\":72.4,\"relative_humidity_2m\":44,"
"\"apparent_temperature\":70.1,\"weather_code\":61,\"wind_speed_10m\":5.0},"
"\"hourly\":{\"time\":[1718377200,1718380800,1718384400,1718388000],"
"\"temperature_2m\":[68.0,72.0,75.0,73.0],"
"\"precipitation_probability\":[10,60,20,0]},"
"\"daily\":{\"time\":[1718348400,1718434800,1718521200,1718607600,1718694000],"
"\"weather_code\":[0,3,61,71,95],"
"\"temperature_2m_max\":[78,75,68,40,80],"
"\"temperature_2m_min\":[61,60,55,30,62],"
"\"sunrise\":[1718370000],\"sunset\":[1718420400]}"
"}";

void test_weather_code_mapping(void)
{
    TEST_ASSERT_EQUAL_INT(WX_CLEAR,   weather_icon_for_code(0));
    TEST_ASSERT_EQUAL_INT(WX_CLOUDY,  weather_icon_for_code(3));
    TEST_ASSERT_EQUAL_INT(WX_RAIN,    weather_icon_for_code(61));
    TEST_ASSERT_EQUAL_INT(WX_SNOW,    weather_icon_for_code(71));
    TEST_ASSERT_EQUAL_INT(WX_THUNDER, weather_icon_for_code(95));
}

void test_weather_parse_current(void)
{
    WeatherModel m;
    m.valid = false;
    bool ok = weather_parse(kSampleJson, strlen(kSampleJson), 1718380800, &m);
    TEST_ASSERT_TRUE(ok);
    TEST_ASSERT_TRUE(m.valid);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 72.4f, m.current_temp);
    TEST_ASSERT_EQUAL_INT(44, m.humidity);
    TEST_ASSERT_EQUAL_INT(WX_RAIN, m.current_icon);
    TEST_ASSERT_EQUAL_INT(-25200, m.utc_offset_sec);
}

void test_weather_parse_hourly_slice(void)
{
    WeatherModel m;
    m.valid = false;
    // now = 1718380800 → first hourly entry at/after is index 1 (temp 72)
    weather_parse(kSampleJson, strlen(kSampleJson), 1718380800, &m);
    TEST_ASSERT_EQUAL_INT(3, m.hour_count);            // indices 1,2,3
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 72.0f, m.hours[0].temp);
    TEST_ASSERT_EQUAL_INT(60, m.hours[0].precip_prob);
}

void test_weather_parse_daily_and_sun(void)
{
    WeatherModel m;
    m.valid = false;
    weather_parse(kSampleJson, strlen(kSampleJson), 1718380800, &m);
    TEST_ASSERT_EQUAL_INT(5, m.day_count);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 78.0f, m.days[0].temp_max);
    TEST_ASSERT_EQUAL_INT(WX_SNOW, m.days[3].icon);    // code 71
    // sunrise 1718370000 + (-25200) = 1718344800 → 06:00 local
    TEST_ASSERT_EQUAL_INT(6 * 60, m.sunrise_min);
}

// ---------------------------------------------------------------------------
int main(int, char **)
{
    UNITY_BEGIN();
    RUN_TEST(test_chart_temp_range_padding);
    RUN_TEST(test_chart_temp_y_inverts);
    RUN_TEST(test_chart_precip_h);
    RUN_TEST(test_is_daytime);
    RUN_TEST(test_next_wake_minutes);
    RUN_TEST(test_weather_due);
    RUN_TEST(test_clock_angles);
    RUN_TEST(test_clock_hand_tip_points_up_at_zero);
    RUN_TEST(test_weather_code_mapping);
    RUN_TEST(test_weather_parse_current);
    RUN_TEST(test_weather_parse_hourly_slice);
    RUN_TEST(test_weather_parse_daily_and_sun);
    return UNITY_END();
}
