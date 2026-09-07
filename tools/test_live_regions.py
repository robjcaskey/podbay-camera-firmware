#!/usr/bin/env python3
"""Opt-in, bounded protocol smoke test; never deploys, flashes, or reboots.

Run with --self-test for hardware-independent parser/state tests. A device run
requires exclusive access arranged by the caller, explicit ROI arguments, and
--accept-camera-changes. It tests packet provenance, not optical frame origin.
"""

from __future__ import annotations

import argparse
import collections
import hashlib
import json
import socket
import struct
import threading
import time
import unittest
from pathlib import Path


HEADER = struct.Struct("<4sHHIIQQIIIIIIII")
REGION = struct.Struct("<QQIIIIIIII")
REPOSITORY = Path(__file__).resolve().parents[1]
MAX_PAYLOAD = 16_000_000


def endpoint(value):
    host, port = value.rsplit(":", 1)
    return host, int(port)


def line_command(address, command, timeout=3.0):
    with socket.create_connection(address, timeout=timeout) as stream:
        stream.settimeout(timeout)
        stream.sendall((command + "\n").encode("ascii"))
        response = bytearray()
        while not response.endswith(b"\n"):
            value = stream.recv(1)
            if not value:
                raise RuntimeError(f"EOF responding to {command}")
            response.extend(value)
            if len(response) > 512:
                raise RuntimeError("oversized control reply")
        return response.decode("ascii").strip()


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


def parse_header(data):
    require(len(data) == 64, "incorrect header length")
    values = HEADER.unpack(data)
    keys = ("magic", "version", "header_bytes", "status", "format", "sequence",
            "timestamp_ns", "x", "y", "width", "height", "stride", "payload_bytes",
            "pixel", "planes")
    header = dict(zip(keys, values))
    require(header["version"] == 1 and header["header_bytes"] == 64, "bad packet version")
    require(header["payload_bytes"] <= MAX_PAYLOAD, "oversized image payload")
    magic = header["magic"]
    require(magic in (b"ORG1", b"ORE1", b"OTH1", b"OTM1"), "unknown packet magic")
    if magic == b"ORG1":
        require(header["status"] == 0 and header["format"] == 4
                and header["payload_bytes"] == 48 and header["stride"] == 0
                and header["pixel"] == 0 and header["planes"] == 0, "bad region header")
    elif magic == b"ORE1":
        require(header["status"] in (1, 2) and header["format"] == 1
                and header["width"] > 0 and header["width"] % 4 == 0
                and header["height"] > 0 and header["height"] % 2 == 0
                and header["stride"] == header["width"] // 4 * 5
                and header["payload_bytes"] == header["stride"] * header["height"]
                and header["pixel"] == 32 and header["planes"] == 1, "bad eye header")
    elif magic == b"OTH1":
        require(header["status"] == 0 and header["format"] == 3
                and header["pixel"] == 16 and header["width"] > 0 and header["height"] > 0
                and header["stride"] == header["width"] * 2
                and header["payload_bytes"] == header["stride"] * header["height"], "bad context header")
    else:
        require(header["status"] == 0 and header["format"] == 4
                and header["payload_bytes"] <= 4096, "bad telemetry header")
    return header


def region_geometry(header, payload):
    require(len(payload) == REGION.size == 48, "bad region payload size")
    session, generation, mask, lx, ly, rx, ry, width, height, discarded = REGION.unpack(payload)
    require(session > 0 and mask in (1, 2, 3) and discarded <= 4, "bad region state")
    require(width > 0 and width % 4 == 0 and height > 0 and height % 2 == 0,
            "bad region crop size")
    geometry = (header["x"], header["y"], mask, lx, ly, rx, ry, width, height)
    for eye_id, (x, y) in enumerate(((lx, ly), (rx, ry)), 1):
        if mask & (1 << (eye_id - 1)):
            require(x % 4 == 0 and y % 2 == 0 and x >= header["x"] and y >= header["y"]
                    and x + width <= header["x"] + header["width"]
                    and y + height <= header["y"] + header["height"], "active crop outside band")
    return session, generation, discarded, geometry


class Validator:
    """Bounded state; consume every active packet without retaining image bytes."""

    def __init__(self, session, band_size, expected, ordinary_gap, transition_budget):
        self.session = session
        self.band_size = band_size
        self.expected = {0: expected}
        self.authorized_at = {}
        self.ordinary_gap = ordinary_gap
        self.transition_budget = transition_budget
        self.source = None
        self.last_complete = None
        self.counts = collections.Counter()
        self.sources = []
        self.packet_count = 0
        self.context_seen = False

    def authorize(self, generation, geometry, now):
        require(generation not in self.expected and len(self.expected) < 16, "duplicate/excess authorization")
        self.expected[generation] = geometry
        self.authorized_at[generation] = now

    def consume(self, header, payload, now):
        self.packet_count += 1
        magic = header["magic"]
        if magic == b"ORG1":
            session, generation, discarded, geometry = region_geometry(header, payload)
            require(session == self.session, "session changed")
            require((header["width"], header["height"]) == self.band_size, "band resized")
            require(self.expected.get(generation) == geometry, "unrequested applied geometry/generation")
            if self.source is None:
                require(generation == 0 and header["sequence"] == 0 and discarded == 0,
                        "invalid initial region source")
            else:
                old = self.source
                require(old["complete"], "missing active eye before next source")
                require(generation >= old["generation"], "generation regressed")
                require(header["timestamp_ns"] > old["timestamp_ns"], "source clock regressed")
                require(header["sequence"] == old["sequence"] + discarded + 1,
                        "source sequence/discard mismatch")
                require(generation != old["generation"] or discarded == 0,
                        "discard without new applied transaction")
                if generation != old["generation"]:
                    require(now - self.authorized_at[generation] <= self.transition_budget,
                            "applied transaction exceeded bounded deadline")
            require(len(self.sources) < 4096, "source recording limit reached")
            self.source = {
                "sequence": header["sequence"], "timestamp_ns": header["timestamp_ns"],
                "generation": generation, "discarded": discarded, "geometry": geometry,
                "region_arrival_monotonic": now, "region_arrival_unix_ns": time.time_ns(),
                "complete": False, "seen_mask": 0, "eye_sha256": {},
            }
            self.sources.append(self.source)
            self.context_seen = False
            return
        if magic == b"OTM1":
            return
        require(self.source is not None, "image precedes region metadata")
        source = self.source
        require((header["sequence"], header["timestamp_ns"]) ==
                (source["sequence"], source["timestamp_ns"]), "image source key mismatch")
        if magic == b"OTH1":
            require((header["x"], header["y"]) == source["geometry"][:2], "context origin mismatch")
            require(not source["seen_mask"], "context after eye payload")
            require(not self.context_seen, "duplicate context packet")
            self.context_seen = True
            return
        eye_id = header["status"]
        bit = 1 << (eye_id - 1)
        geometry = source["geometry"]
        mask = geometry[2]
        require(mask & bit and not source["seen_mask"] & bit, "evicted or duplicate eye")
        require(eye_id != 2 or not mask & 1 or source["seen_mask"] & 1, "eye order mismatch")
        offset = 3 + (eye_id - 1) * 2
        require((header["x"], header["y"]) == geometry[offset:offset + 2]
                and (header["width"], header["height"]) == geometry[7:9], "eye geometry mismatch")
        source["seen_mask"] |= bit
        source["eye_sha256"][str(eye_id)] = hashlib.sha256(payload).hexdigest()
        if source["seen_mask"] == mask:
            source["complete"] = True
            source["complete_arrival_monotonic"] = now
            if self.last_complete is not None:
                gap = now - self.last_complete["complete_arrival_monotonic"]
                source["complete_set_gap_s"] = gap
                allowed = (self.transition_budget if source["generation"] != self.last_complete["generation"]
                           else self.ordinary_gap)
                require(gap <= allowed, f"complete-source gap {gap:.3f}s exceeds {allowed:.3f}s")
            self.last_complete = source
            self.counts[source["generation"]] += 1


class Reader(threading.Thread):
    def __init__(self, stream, validator, deadline):
        super().__init__(name="live-region-smoke-reader", daemon=True)
        self.stream = stream
        self.validator = validator
        self.deadline = deadline
        self.condition = threading.Condition()
        self.stopping = threading.Event()
        self.error = None

    def receive_exact(self, length):
        result = bytearray()
        while len(result) < length:
            require(not self.stopping.is_set(), "reader stopped")
            require(time.monotonic() < self.deadline, "overall test deadline reached")
            try:
                value = self.stream.recv(length - len(result))
            except socket.timeout:
                continue
            require(value, "camera data connection closed")
            result.extend(value)
        return bytes(result)

    def run(self):
        try:
            while not self.stopping.is_set():
                header = parse_header(self.receive_exact(64))
                payload = self.receive_exact(header["payload_bytes"])
                now = time.monotonic()
                with self.condition:
                    self.validator.consume(header, payload, now)
                    self.condition.notify_all()
        except Exception as error:
            if not self.stopping.is_set():
                with self.condition:
                    self.error = str(error)
                    self.condition.notify_all()

    def wait_sets(self, generation, count, deadline):
        with self.condition:
            while self.validator.counts[generation] < count:
                require(self.error is None, f"reader: {self.error}")
                remaining = min(deadline, self.deadline) - time.monotonic()
                require(remaining > 0, f"generation {generation} complete-set deadline")
                self.condition.wait(min(remaining, 0.2))

    def close(self):
        self.stopping.set()
        try:
            self.stream.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
        self.stream.close()
        self.join(timeout=2)
        require(not self.is_alive(), "reader failed to terminate")


def command_for(session, generation, geometry):
    return "REGION SET 1 " + " ".join(map(str, (session, generation, *geometry)))


def run(args):
    require(args.accept_camera_changes, "device test requires --accept-camera-changes")
    require(5 <= args.duration <= 120, "duration must be 5..120 seconds")
    require(args.shift > 0 and args.shift % 2 == 0, "shift must be positive and even")
    output = Path(args.output_dir).expanduser().resolve()
    require(output != REPOSITORY and REPOSITORY not in output.parents, "output must be outside repository")
    output.mkdir(parents=True, exist_ok=True)
    summary_path = output / "live-regions-summary.json"
    require(not summary_path.exists(), "summary already exists; choose a fresh output directory")
    camera, control = endpoint(args.camera), endpoint(args.control)
    started = time.monotonic()
    deadline = started + args.duration
    summary = {"schema": "podbay-live-region-smoke-v1", "passed": False,
               "camera": args.camera, "control": args.control, "started_unix_ns": time.time_ns(),
               "limitations": ["metadata smoke test; no independent optical-origin reference",
                               "camera timestamp is post-extraction wall time, not hardware exposure time",
                               "discard counts cover consumed buffers, not unqueued physical exposures"],
               "commands": [], "restoration": []}
    reader = None
    mode = None
    mutated = False
    original = None
    try:
        summary["version"] = line_command(camera, "VERSION")
        require(line_command(camera, "REGION_CAPS") == "OK REGION_CAPS 1", "region extension unavailable")
        sensor_reply = line_command(camera, "SENSOR GET")
        fields = sensor_reply.split()
        require(fields[:2] == ["OK", "SENSOR"] and len(fields) == 9, "unexpected SENSOR GET")
        mode = tuple(map(int, fields[2:]))
        x, y, band_w, band_h, binning, out_w, out_h = mode
        require(binning == 1 and (band_w, band_h) == (out_w, out_h), "requires native 1x1 band")
        require(x >= 0 and y >= args.shift and x + band_w <= 8000
                and y + band_h + args.shift <= 6000, "up/down move exceeds sensor bounds")
        original = (x, y, 3, *args.left, *args.right, *args.eye_size)
        dummy_header = {"x": x, "y": y, "width": band_w, "height": band_h}
        for origin_y in (y - args.shift, y, y + args.shift):
            geometry = (x, origin_y, *original[2:])
            region_geometry(dict(dummy_header, y=origin_y), REGION.pack(1, 0, *geometry[2:], 0))
        focus_before = line_command(control, "FOCUS STATUS")
        exposure_before = line_command(control, "EXPOSURE GET")
        require(focus_before.startswith("FOCUS STATUS TARGET "), "unexpected focus status")
        exposure_fields = exposure_before.split()
        require(len(exposure_fields) == 4 and exposure_fields[0] == "EXPOSURE"
                and exposure_fields[2] == "FRAME_LENGTH", "unexpected exposure status")
        frame_length = int(exposure_fields[3])
        require(1 <= frame_length <= 8193, "frame length outside smoke-test timing envelope")
        period = max(1 / 42, frame_length / 700 / 42)
        budget = min(6.5, max(1.0, 4 * period + 0.5))
        ordinary_gap = max(0.25, 3 * period)
        summary.update(initial_sensor=sensor_reply, initial_focus=focus_before,
                       initial_exposure=exposure_before, transition_budget_s=budget,
                       ordinary_gap_s=ordinary_gap, deadline_s=args.duration)
        session = time.time_ns()
        summary["session"] = session
        stream = socket.create_connection(camera, timeout=3)
        stream.settimeout(0.2)
        command = "STREAM_REGIONS 1 " + " ".join(map(str, (session, 0, 3, *args.left,
                  *args.right, *args.eye_size, 0, 0, 0, 0)))
        stream.sendall((command + "\n").encode("ascii"))
        validator = Validator(session, (band_w, band_h), original, ordinary_gap, budget)
        reader = Reader(stream, validator, deadline)
        reader.start()
        reader.wait_sets(0, 3, time.monotonic() + budget + ordinary_gap * 3)
        plan = [
            ("up", (x, y - args.shift, *original[2:])),
            ("down", (x, y + args.shift, *original[2:])),
            ("evict_eye_2", (x, y + args.shift, 1, *original[3:])),
            ("evict_eye_1", (x, y + args.shift, 2, *original[3:])),
            ("restore_pair_and_origin", original),
        ]
        for generation, (label, geometry) in enumerate(plan, 1):
            require(time.monotonic() < deadline, "overall test deadline reached")
            with reader.condition:
                sent = time.monotonic()
                validator.authorize(generation, geometry, sent)
            mutated = True  # A failed control read may still have applied the request.
            reply = line_command(control, command_for(session, generation, geometry), timeout=budget)
            queued_at = time.monotonic()
            summary["commands"].append({"label": label, "generation": generation,
                "geometry": geometry, "sent_monotonic": sent, "queued_reply_monotonic": queued_at,
                "reply": reply})
            require(reply == f"OK REGION QUEUED {session} {generation}", "unexpected queue acknowledgement")
            reader.wait_sets(generation, 3, sent + budget + ordinary_gap * 3)
            with reader.condition:
                first = next(s for s in validator.sources if s["generation"] == generation)
                summary["commands"][-1].update(first_region_arrival_monotonic=first["region_arrival_monotonic"],
                    first_complete_arrival_monotonic=first["complete_arrival_monotonic"],
                    applied_sequence=first["sequence"], applied_timestamp_ns=first["timestamp_ns"],
                    discarded=first["discarded"])
            # Duplicate generation and old session must not alter applied state.
            if generation == 1:
                for rejected in (command_for(session, generation, geometry),
                                 command_for(session - 1, generation + 1, geometry),
                                 command_for(session, generation + 1, (x, y, 0, *original[3:])),
                                 command_for(session, generation + 1, (x, y, 1, 8000,
                                             original[4], *original[5:]))):
                    reply = line_command(control, rejected, timeout=budget)
                    summary["commands"].append({"rejected_command": rejected, "reply": reply})
                    require(reply.startswith("ERR "), "invalid/stale request was accepted")
        summary["final_focus"] = line_command(control, "FOCUS STATUS", timeout=budget)
        summary["final_exposure"] = line_command(control, "EXPOSURE GET", timeout=budget)
        def focus_identity(reply):
            fields = reply.split()
            return tuple(fields[fields.index(key) + 1] for key in ("TARGET", "GENERATION"))
        require(focus_identity(summary["final_focus"]) == focus_identity(focus_before), "focus target/generation changed")
        require(summary["final_exposure"] == exposure_before, "exposure/frame length changed")
        with reader.condition:
            require(reader.error is None, f"reader: {reader.error}")
        reader.close()
        reader = None
        summary["sources"] = validator.sources
        summary["packets"] = validator.packet_count
        summary["complete_sets_per_generation"] = dict(validator.counts)
        final_sensor = line_command(camera, "SENSOR GET")
        summary["final_sensor"] = final_sensor
        require(final_sensor == sensor_reply, "initial sensor mode not restored")
        summary["passed"] = True
    except Exception as error:
        summary["error"] = str(error)
    finally:
        if reader is not None:
            try:
                reader.close()
            except Exception as error:
                summary["reader_close_error"] = str(error)
            summary["sources"] = reader.validator.sources
            summary["packets"] = reader.validator.packet_count
            summary["complete_sets_per_generation"] = dict(reader.validator.counts)
        if not summary["passed"] and mutated and mode is not None and original is not None:
            # Restore only the known initial volatile geometry. Never reset,
            # flash, reboot, or unload anything on failure.
            x, y, width, height, binning, _, _ = mode
            for address, command in (
                (camera, f"SENSOR SET {x} {y} {width} {height} {binning}"),
                (control, "ROI SET " + " ".join(map(str, original[3:]))),
            ):
                try:
                    reply = line_command(address, command, timeout=7)
                    summary["restoration"].append({"command": command, "reply": reply,
                                                   "ok": reply.startswith("OK ")})
                except Exception as error:
                    summary["restoration"].append({"command": command, "error": str(error), "ok": False})
        summary["elapsed_s"] = time.monotonic() - started
        with summary_path.open("x", encoding="utf-8") as output_file:
            json.dump(summary, output_file, indent=2)
            output_file.write("\n")
        print(json.dumps({"passed": summary["passed"], "summary": str(summary_path),
                          "error": summary.get("error"), "restoration": summary["restoration"]}))
    return 0 if summary["passed"] else 1


class ProtocolTests(unittest.TestCase):
    def test_header_bounds(self):
        data = HEADER.pack(b"ORG1", 1, 64, 0, 4, 0, 100, 0, 2000, 8000, 384, 0, 48, 0, 0)
        self.assertEqual(parse_header(data)["payload_bytes"], 48)
        with self.assertRaises(RuntimeError):
            parse_header(data[:-1])
        corrupt = bytearray(data)
        struct.pack_into("<I", corrupt, 52, MAX_PAYLOAD + 1)
        with self.assertRaises(RuntimeError):
            parse_header(corrupt)

    def test_eviction_sequence_and_generation(self):
        geometry = (0, 2000, 1, 400, 2100, 999999, 999999, 640, 192)
        validator = Validator(10, (8000, 384), geometry, 0.5, 2)
        header = parse_header(HEADER.pack(b"ORG1", 1, 64, 0, 4, 0, 100, 0, 2000,
                                         8000, 384, 0, 48, 0, 0))
        validator.consume(header, REGION.pack(10, 0, *geometry[2:], 0), 1.0)
        eye = parse_header(HEADER.pack(b"ORE1", 1, 64, 1, 1, 0, 100, 400, 2100,
                                      640, 192, 800, 153600, 32, 1))
        validator.consume(eye, b"test fixture", 1.01)
        self.assertEqual(validator.counts[0], 1)
        with self.assertRaises(RuntimeError):
            validator.consume(eye, b"duplicate", 1.02)
        moved = (0, 2002, *geometry[2:])
        validator.authorize(1, moved, 1.1)
        next_header = dict(header, sequence=4, timestamp_ns=200, y=2002)
        validator.consume(next_header, REGION.pack(10, 1, *moved[2:], 3), 1.2)
        with self.assertRaises(RuntimeError):
            validator.consume(dict(eye, sequence=4, timestamp_ns=200, status=2), b"absent", 1.21)

    def test_unchanged_generation_cannot_change_membership(self):
        geometry = (0, 2000, 1, 400, 2100, 1600, 2100, 640, 192)
        validator = Validator(10, (8000, 384), geometry, 0.5, 2)
        header = parse_header(HEADER.pack(b"ORG1", 1, 64, 0, 4, 0, 100, 0, 2000,
                                         8000, 384, 0, 48, 0, 0))
        changed = (0, 2000, 3, *geometry[3:])
        with self.assertRaises(RuntimeError):
            validator.consume(header, REGION.pack(10, 0, *changed[2:], 0), 1.0)

    def test_missing_active_eye_cannot_be_excused_by_discard(self):
        geometry = (0, 2000, 3, 400, 2100, 1600, 2100, 640, 192)
        validator = Validator(10, (8000, 384), geometry, 0.5, 2)
        header = parse_header(HEADER.pack(b"ORG1", 1, 64, 0, 4, 0, 100, 0, 2000,
                                         8000, 384, 0, 48, 0, 0))
        validator.consume(header, REGION.pack(10, 0, *geometry[2:], 0), 1.0)
        validator.authorize(1, geometry, 1.1)
        with self.assertRaises(RuntimeError):
            validator.consume(dict(header, sequence=5, timestamp_ns=200),
                              REGION.pack(10, 1, *geometry[2:], 4), 1.2)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--self-test", action="store_true")
    parser.add_argument("--accept-camera-changes", action="store_true")
    parser.add_argument("--camera", help="data HOST:PORT")
    parser.add_argument("--control", help="control HOST:PORT")
    parser.add_argument("--left", nargs=2, type=int, metavar=("X", "Y"))
    parser.add_argument("--right", nargs=2, type=int, metavar=("X", "Y"))
    parser.add_argument("--eye-size", nargs=2, type=int, metavar=("W", "H"))
    parser.add_argument("--output-dir")
    parser.add_argument("--shift", type=int, default=8)
    parser.add_argument("--duration", type=float, default=45)
    args = parser.parse_args()
    if args.self_test:
        result = unittest.TextTestRunner(verbosity=2).run(unittest.defaultTestLoader.loadTestsFromTestCase(ProtocolTests))
        return 0 if result.wasSuccessful() else 1
    if not args.accept_camera_changes:
        parser.error("device test requires --accept-camera-changes")
    for name in ("camera", "control", "left", "right", "eye_size", "output_dir"):
        if getattr(args, name) is None:
            parser.error(f"--{name.replace('_', '-')} is required for device tests")
    return run(args)


if __name__ == "__main__":
    raise SystemExit(main())
