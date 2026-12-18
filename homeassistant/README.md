# Home Assistant setup for the door sign

The sign reads `sensor.office_door_status` through HA's REST API. Its state is
`free`, `focus`, `busy` or `away`, and its attributes carry `until` ("2:30"),
`label` and `next_check` (seconds until the sign should look again).

## Install

1. Copy `custom_templates/office_door.jinja` to `<config>/custom_templates/` and
   `packages/office_door.yaml` to `<config>/packages/`.
2. Make sure `configuration.yaml` loads packages:
   ```yaml
   homeassistant:
     packages: !include_dir_named packages
   ```
3. Edit `busy_calendars` at the top of `office_door.jinja` to your calendar
   entities (work, personal). Leave the Family calendar out unless you want
   its timed events to turn the door red.
4. Change both `webhook_id`s in the package to something long and random.
5. Restart HA, then make a long-lived access token (Profile → Security) for
   `DOOR_STATUS_TOKEN` in the firmware config.

## How the status is decided

manual override → a timed event on a busy calendar (FOCUS if its title has
"focus", otherwise BUSY) → the focus toggle → FREE. All-day events are ignored.
When free and a meeting starts within the hour, the label reads "Busy at 3:00".

`next_check` is the time until the next known change (an event starting or
ending, or an override expiring), capped at `day_max_wait` (20 min) during the
day so changes made in HA still show up, and longer overnight.

## Work calendar

If the work calendar is a Google Workspace account, share it with your personal
Google account as "See only free/busy" (if the workspace admin allows external
sharing) and add it to HA's Google Calendar integration. HA shows free/busy-only
calendars as "Busy" events, which is all the sign needs. Focus-time events will
then also read as Busy, so use the focus toggle or a personal "Focus" event.

## Hooks from other machines

Set the door from anything on the LAN:

```bash
curl -X POST http://HA:8123/api/webhook/office-door-set-CHANGE-ME \
     -H 'Content-Type: application/json' -d '{"state":"busy","minutes":30}'
curl -X POST http://HA:8123/api/webhook/office-door-set-CHANGE-ME \
     -H 'Content-Type: application/json' -d '{"state":"auto"}'   # back to calendars
```

Ideas: a macOS Shortcut on a Focus mode, a script that watches for a Zoom or
Meet window, or a Stream Deck button.

The sign can't be woken over the network (it's in deep sleep), so a change shows
up at its next check, at most `day_max_wait` later. Press the green button to
check right away.

## Tests

`python3 homeassistant/test_office_door_template.py` runs the macro under plain
Jinja with HA's helpers mocked. It checks the logic, not HA itself.
