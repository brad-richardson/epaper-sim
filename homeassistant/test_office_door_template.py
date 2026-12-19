"""Rough check of custom_templates/office_door.jinja outside Home Assistant.

HA's template helpers are mocked with plain functions, so this checks the
macro's logic, not HA itself.  python3 homeassistant/test_office_door_template.py
"""
import json
import time
import unittest
from datetime import datetime
from pathlib import Path

import jinja2

HERE = Path(__file__).parent
NOON = datetime(2026, 12, 18, 12, 0).timestamp()


def render(entities, now_ts=NOON):
    def states(eid):
        return entities.get(eid, {}).get("state", "unknown")

    def state_attr(eid, attr):
        return entities.get(eid, {}).get(attr)

    def is_state(eid, value):
        return states(eid) == value

    def as_timestamp(value, default=None):
        try:
            return datetime.strptime(str(value), "%Y-%m-%d %H:%M:%S").timestamp()
        except ValueError:
            return default

    def timestamp_custom(ts, fmt, local=True):
        return time.strftime(fmt, time.localtime(ts))

    env = jinja2.Environment(loader=jinja2.FileSystemLoader(HERE / "custom_templates"),
                             extensions=["jinja2.ext.loopcontrols"])
    env.globals.update(states=states, state_attr=state_attr, is_state=is_state,
                       as_timestamp=as_timestamp)
    env.filters.update(timestamp_custom=timestamp_custom, to_json=json.dumps)
    tpl = env.from_string("{% from 'office_door.jinja' import office_door %}{{ office_door(now_ts) }}")
    return json.loads(tpl.render(now_ts=now_ts))


def cal(state, start, end, message="Busy", all_day=False):
    return {"state": state, "start_time": f"2026-12-18 {start}:00",
            "end_time": f"2026-12-18 {end}:00", "message": message, "all_day": all_day}


class OfficeDoorTemplateTest(unittest.TestCase):
    def test_free_with_no_events(self):
        doc = render({"calendar.work": {"state": "off"}})
        self.assertEqual(doc["state"], "free")
        self.assertEqual(doc["next_check"], 1200)

    def test_meeting_now(self):
        doc = render({"calendar.work": cal("on", "11:30", "12:30")})
        self.assertEqual(doc["state"], "busy")
        self.assertEqual(doc["until"], "12:30")
        self.assertEqual(doc["next_check"], 1200)  # capped by day_max_wait

    def test_focus_event(self):
        doc = render({"calendar.brad": cal("on", "11:00", "13:00", message="Focus time")})
        self.assertEqual(doc["state"], "focus")
        self.assertEqual(doc["until"], "1:00")

    def test_busy_beats_focus(self):
        doc = render({"calendar.brad": cal("on", "11:00", "13:00", message="Focus time"),
                      "calendar.work": cal("on", "11:45", "12:15")})
        self.assertEqual(doc["state"], "busy")
        self.assertEqual(doc["until"], "12:15")

    def test_all_day_ignored(self):
        doc = render({"calendar.brad": cal("on", "00:00", "23:59", message="Birthday", all_day=True)})
        self.assertEqual(doc["state"], "free")

    def test_upcoming_meeting_label_and_wakeup(self):
        doc = render({"calendar.work": cal("off", "12:40", "13:00")})
        self.assertEqual(doc["state"], "free")
        self.assertEqual(doc["label"], "Busy at 12:40")
        self.assertEqual(doc["next_check"], 1200)

    def test_long_gap_capped_by_day(self):
        doc = render({"calendar.work": cal("off", "12:10", "13:00")})
        self.assertEqual(doc["next_check"], 10 * 60 + 20)  # wakes right as it starts
        doc = render({"calendar.work": cal("off", "17:00", "18:00")})
        self.assertEqual(doc["next_check"], 1200)
        self.assertEqual(doc["label"], "")

    def test_focus_toggle(self):
        doc = render({"input_boolean.office_door_focus": {"state": "on"}})
        self.assertEqual(doc["state"], "focus")

    def test_override_forever_and_timed(self):
        forever = {"input_select.office_door_override": {"state": "away"},
                   "input_datetime.office_door_override_until": {"state": "1970-01-01 00:00:00"}}
        self.assertEqual(render(forever)["state"], "away")
        timed = {"input_select.office_door_override": {"state": "busy"},
                 "input_datetime.office_door_override_until": {"state": "2026-12-18 12:20:00"}}
        doc = render(timed)
        self.assertEqual((doc["state"], doc["until"]), ("busy", "12:20"))
        expired = {"input_select.office_door_override": {"state": "busy"},
                   "input_datetime.office_door_override_until": {"state": "2026-12-18 11:00:00"}}
        self.assertEqual(render(expired)["state"], "free")

    def test_quiet_hours(self):
        night = datetime(2026, 12, 18, 22, 0).timestamp()
        self.assertEqual(render({}, now_ts=night)["next_check"], 6 * 3600)


if __name__ == "__main__":
    unittest.main()
