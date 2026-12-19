"""python3 -m unittest discover -s tools"""
import unittest
from datetime import datetime, timedelta

from door_server import (Config, Override, Store, apply_button, apply_set,
                         compute_status, fmt_time, parse_duration, parse_until)

NOON = datetime(2026, 12, 18, 12, 0, 0)
CFG = Config()


class DoorServerTest(unittest.TestCase):
    def test_default_is_free_and_polls(self):
        doc = compute_status(Store(), NOON, CFG)
        self.assertEqual(doc, {"state": "free", "next_check": 600})

    def test_busy_for_30_minutes(self):
        s = Store()
        apply_set(s, {"state": "busy", "minutes": 30}, NOON)
        doc = compute_status(s, NOON, CFG)
        self.assertEqual(doc["state"], "busy")
        self.assertEqual(doc["until"], "12:30")
        self.assertEqual(doc["next_check"], 30 * 60 + 15)

    def test_override_expires_back_to_free(self):
        s = Store()
        apply_set(s, {"state": "focus", "minutes": 5}, NOON)
        doc = compute_status(s, NOON + timedelta(minutes=6), CFG)
        self.assertEqual(doc["state"], "free")
        self.assertNotIn("until", doc)

    def test_until_rolls_to_tomorrow(self):
        when = parse_until("9:00", NOON)
        self.assertEqual(when, datetime(2026, 12, 19, 9, 0))
        self.assertEqual(parse_until("3pm", NOON), datetime(2026, 12, 18, 15, 0))
        self.assertEqual(parse_until("12am", NOON), datetime(2026, 12, 19, 0, 0))

    def test_quiet_hours_sleep_until_morning(self):
        night = datetime(2026, 12, 18, 22, 0)
        doc = compute_status(Store(), night, CFG)
        self.assertEqual(doc["next_check"], 9 * 3600)

    def test_next_check_clamped(self):
        s = Store(override=Override(state="busy", until=(NOON + timedelta(seconds=5)).timestamp()))
        self.assertEqual(compute_status(s, NOON, CFG)["next_check"], 60)

    def test_bad_state_rejected(self):
        with self.assertRaises(ValueError):
            apply_set(Store(), {"state": "purple"}, NOON)

    def test_buttons(self):
        s = Store()
        apply_button(s, "middle", NOON)
        self.assertEqual(compute_status(s, NOON, CFG)["state"], "focus")
        apply_button(s, "middle", NOON)
        self.assertEqual(compute_status(s, NOON, CFG)["state"], "free")
        apply_set(s, {"state": "busy"}, NOON)
        apply_button(s, "left", NOON)
        self.assertEqual(compute_status(s, NOON, CFG)["state"], "free")

    def test_helpers(self):
        self.assertEqual(fmt_time(datetime(2026, 1, 1, 14, 5)), "2:05")
        self.assertEqual(fmt_time(datetime(2026, 1, 1, 0, 30)), "12:30")
        self.assertEqual(parse_duration("90").total_seconds(), 5400)
        self.assertEqual(parse_duration("1.5h").total_seconds(), 5400)


if __name__ == "__main__":
    unittest.main()
