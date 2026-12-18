#!/usr/bin/env python3
"""Tiny status server for the door sign, for when Home Assistant isn't the source.

Run it on any machine on the LAN (stdlib only, Python 3.9+):

    python3 tools/door_server.py serve --port 8787            # DOOR_TOKEN=... to require a token

Then set the sign from anywhere (a shell, a Shortcut, a Zoom hook):

    python3 tools/door_server.py set busy --for 30m           # "BUSY / Free at 2:30"
    python3 tools/door_server.py set focus --until 15:00 --label "Writing, back soon"
    python3 tools/door_server.py set free
    python3 tools/door_server.py show

or with curl:

    curl -X POST http://HOST:8787/status -d '{"state":"busy","minutes":30}'

The sign polls GET /status. Each answer carries next_check: the seconds until
the status next changes (an override expiring, or quiet hours ending), so the
sign sleeps exactly that long. The middle and left buttons can POST to
/button: middle toggles focus, left clears back to free.
"""
from __future__ import annotations

import argparse
import json
import os
import sys
import threading
import urllib.request
from dataclasses import asdict, dataclass, field
from datetime import datetime, timedelta
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

STATES = ("free", "focus", "busy", "away")
DEFAULT_POLL_S = 600
MIN_POLL_S = 60
MAX_POLL_S = 43200


@dataclass
class Override:
    state: str = "free"
    label: str = ""
    until: float | None = None  # epoch seconds; None = until cleared


@dataclass
class Config:
    quiet_start: int = 21  # no polling between these hours unless something is set
    quiet_end: int = 7
    poll_s: int = DEFAULT_POLL_S


@dataclass
class Store:
    override: Override = field(default_factory=Override)
    battery_mv: int | None = None
    last_seen: float | None = None


def fmt_time(dt: datetime) -> str:
    """2:30, not 02:30 PM: big and readable on the sign."""
    hour = dt.hour % 12 or 12
    return f"{hour}:{dt.minute:02d}"


def parse_duration(text: str) -> timedelta:
    text = text.strip().lower()
    units = {"m": 60, "h": 3600, "s": 1}
    if text[-1] in units:
        return timedelta(seconds=float(text[:-1]) * units[text[-1]])
    return timedelta(minutes=float(text))


def parse_until(text: str, now: datetime) -> datetime:
    """'15:00' or '3:00pm' -> next occurrence today/tomorrow."""
    t = text.strip().lower().replace(" ", "")
    pm = t.endswith("pm")
    am = t.endswith("am")
    t = t.rstrip("apm")
    hh, _, mm = t.partition(":")
    hour, minute = int(hh), int(mm or 0)
    if pm and hour < 12:
        hour += 12
    if am and hour == 12:
        hour = 0
    when = now.replace(hour=hour, minute=minute, second=0, microsecond=0)
    if when <= now:
        when += timedelta(days=1)
    return when


def in_quiet_hours(now: datetime, cfg: Config) -> bool:
    if cfg.quiet_start == cfg.quiet_end:
        return False
    if cfg.quiet_start < cfg.quiet_end:
        return cfg.quiet_start <= now.hour < cfg.quiet_end
    return now.hour >= cfg.quiet_start or now.hour < cfg.quiet_end


def quiet_end_after(now: datetime, cfg: Config) -> datetime:
    end = now.replace(hour=cfg.quiet_end, minute=0, second=0, microsecond=0)
    if end <= now:
        end += timedelta(days=1)
    return end


def compute_status(store: Store, now: datetime, cfg: Config) -> dict:
    ov = store.override
    expired = ov.until is not None and ov.until <= now.timestamp()
    state = "free" if expired else ov.state
    label = "" if expired else ov.label

    doc: dict = {"state": state}
    next_change: datetime | None = None
    if not expired and ov.until is not None:
        until_dt = datetime.fromtimestamp(ov.until)
        doc["until"] = fmt_time(until_dt)
        next_change = until_dt
    if label:
        doc["label"] = label

    if next_change is not None:
        wait = (next_change - now).total_seconds() + 15  # land just after the change
    elif state == "free" and in_quiet_hours(now, cfg):
        wait = (quiet_end_after(now, cfg) - now).total_seconds()
    else:
        wait = cfg.poll_s
    doc["next_check"] = int(min(max(wait, MIN_POLL_S), MAX_POLL_S))
    return doc


def apply_set(store: Store, body: dict, now: datetime) -> None:
    state = str(body.get("state", "")).lower()
    if state not in STATES:
        raise ValueError(f"state must be one of {', '.join(STATES)}")
    until = None
    if body.get("minutes") is not None:
        until = now + timedelta(minutes=float(body["minutes"]))
    elif body.get("until"):
        until = parse_until(str(body["until"]), now)
    store.override = Override(
        state=state,
        label=str(body.get("label", ""))[:47],
        until=until.timestamp() if until else None,
    )


def apply_button(store: Store, button: str, now: datetime) -> None:
    current = compute_status(store, now, Config())["state"]
    if button == "middle":
        store.override = Override(state="free" if current == "focus" else "focus")
    elif button == "left":
        store.override = Override(state="free")


# --------------------------------------------------------------------------- server

class App:
    def __init__(self, path: Path, cfg: Config, token: str):
        self.path, self.cfg, self.token = path, cfg, token
        self.lock = threading.Lock()
        self.store = self._load()

    def _load(self) -> Store:
        try:
            raw = json.loads(self.path.read_text())
            return Store(override=Override(**raw.get("override", {})),
                         battery_mv=raw.get("battery_mv"), last_seen=raw.get("last_seen"))
        except (OSError, ValueError, TypeError):
            return Store()

    def save(self) -> None:
        tmp = self.path.with_suffix(".tmp")
        tmp.write_text(json.dumps(asdict(self.store), indent=2))
        tmp.replace(self.path)


def make_handler(app: App):
    class Handler(BaseHTTPRequestHandler):
        def _authorized(self) -> bool:
            if not app.token:
                return True
            return self.headers.get("Authorization", "") == f"Bearer {app.token}"

        def _send(self, code: int, doc: dict) -> None:
            body = json.dumps(doc).encode()
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def _body(self) -> dict:
            n = int(self.headers.get("Content-Length") or 0)
            if n > 4096:
                raise ValueError("body too large")
            return json.loads(self.rfile.read(n) or b"{}")

        def do_GET(self):  # noqa: N802
            if not self._authorized():
                return self._send(401, {"error": "unauthorized"})
            now = datetime.now()
            with app.lock:
                if self.path == "/status":
                    mv = self.headers.get("X-Battery-mV")
                    if mv and mv.isdigit():
                        app.store.battery_mv = int(mv)
                        app.store.last_seen = now.timestamp()
                        app.save()
                    return self._send(200, compute_status(app.store, now, app.cfg))
                if self.path == "/health":
                    doc = asdict(app.store)
                    doc["status"] = compute_status(app.store, now, app.cfg)
                    return self._send(200, doc)
            self._send(404, {"error": "not found"})

        def do_POST(self):  # noqa: N802
            if not self._authorized():
                return self._send(401, {"error": "unauthorized"})
            now = datetime.now()
            try:
                body = self._body()
                with app.lock:
                    if self.path == "/status":
                        apply_set(app.store, body, now)
                    elif self.path == "/button":
                        apply_button(app.store, str(body.get("button", "")), now)
                    else:
                        return self._send(404, {"error": "not found"})
                    app.save()
                    return self._send(200, compute_status(app.store, now, app.cfg))
            except (ValueError, TypeError) as exc:
                self._send(400, {"error": str(exc)})

        def log_message(self, fmt, *args):
            sys.stderr.write("[door] " + fmt % args + "\n")

    return Handler


# --------------------------------------------------------------------------- CLI

def _request(url: str, token: str, body: dict | None = None) -> dict:
    data = json.dumps(body).encode() if body is not None else None
    req = urllib.request.Request(url, data=data, method="POST" if data else "GET")
    req.add_header("Content-Type", "application/json")
    if token:
        req.add_header("Authorization", f"Bearer {token}")
    with urllib.request.urlopen(req, timeout=5) as resp:
        return json.loads(resp.read())


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    p.add_argument("--url", default=os.environ.get("DOOR_URL", "http://127.0.0.1:8787"))
    p.add_argument("--token", default=os.environ.get("DOOR_TOKEN", ""))
    sub = p.add_subparsers(dest="cmd", required=True)

    s = sub.add_parser("serve")
    s.add_argument("--host", default="0.0.0.0")
    s.add_argument("--port", type=int, default=8787)
    s.add_argument("--state-file", default=os.path.expanduser("~/.door_status.json"))
    s.add_argument("--quiet-start", type=int, default=21)
    s.add_argument("--quiet-end", type=int, default=7)
    s.add_argument("--poll", type=int, default=DEFAULT_POLL_S, help="seconds between polls when nothing is scheduled")

    st = sub.add_parser("set")
    st.add_argument("state", choices=STATES)
    g = st.add_mutually_exclusive_group()
    g.add_argument("--for", dest="duration", help="e.g. 30m, 1.5h")
    g.add_argument("--until", help="e.g. 15:00 or 3pm")
    st.add_argument("--label", default="")

    sub.add_parser("show")

    args = p.parse_args(argv)
    if args.cmd == "serve":
        cfg = Config(quiet_start=args.quiet_start, quiet_end=args.quiet_end, poll_s=args.poll)
        app = App(Path(args.state_file), cfg, args.token)
        server = ThreadingHTTPServer((args.host, args.port), make_handler(app))
        print(f"door server on {args.host}:{args.port} (state in {args.state_file})")
        server.serve_forever()
        return 0

    base = args.url.rstrip("/")
    if args.cmd == "set":
        body: dict = {"state": args.state, "label": args.label}
        if args.duration:
            body["minutes"] = parse_duration(args.duration).total_seconds() / 60
        if args.until:
            body["until"] = args.until
        print(json.dumps(_request(base + "/status", args.token, body)))
    else:
        print(json.dumps(_request(base + "/health", args.token), indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())
