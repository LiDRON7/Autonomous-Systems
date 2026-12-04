#!/usr/bin/env python3
"""Print one flight's mission timeline from a ROS 2 MCAP bag."""

import argparse
from bisect import bisect_right
import json
from pathlib import Path
from struct import error as StructError
import sys
from typing import NamedTuple

from mcap.exceptions import McapError
from mcap.records import Channel, Message, Schema
from mcap.stream_reader import StreamReader
from rosbags.serde import SerdeError
from rosbags.typesys import Stores, TypesysError, get_typestore, get_types_from_idl, get_types_from_msg
from zstandard import ZstdError

STATUS = "/autonomy/status"
PREFLIGHT = "/autonomy/preflight_result"
VEHICLE = "/fmu/out/vehicle_status"
ACK = "/fmu/out/vehicle_command_ack"
SYNC = "/fmu/out/timesync_status"
TOPICS = {STATUS, PREFLIGHT, VEHICLE, ACK, SYNC}


class Sample(NamedTuple):
    recorded_ns: int
    topic: str
    message: object


def warn(message):
    print(f"warning: {message}", file=sys.stderr)


def bag_files(path):
    if path.is_file() and path.suffix == ".mcap":
        return [path]
    files = sorted(path.glob("*.mcap")) if path.is_dir() else []
    if not files and path.is_dir():
        files = sorted(path.rglob("*.mcap"))
    if not files:
        raise ValueError(f"no MCAP files found at {path}")
    if len({file.parent for file in files}) != 1:
        raise ValueError("multiple bag directories found; pass one flight's bag directory")
    return files


def read_samples(path):
    channels, schemas, types = {}, {}, {}
    store = get_typestore(Stores.ROS2_JAZZY)
    # Streaming also works without metadata.yaml or a complete MCAP footer.
    with path.open("rb") as stream:
        records = iter(StreamReader(stream, validate_crcs=True).records)
        while True:
            try:
                record = next(records)
            except StopIteration:
                return
            except (McapError, StructError, ValueError, RuntimeError, ZstdError) as exc:
                warn(f"{path.name}: stopped at unreadable data; kept earlier messages "
                     f"({exc or type(exc).__name__})")
                return

            if isinstance(record, Channel):
                channels[record.id] = record
            elif isinstance(record, Schema):
                schemas[record.id] = record
            elif isinstance(record, Message):
                channel = channels.get(record.channel_id)
                if channel is None or channel.topic not in TOPICS:
                    continue
                schema = schemas.get(channel.schema_id)
                if schema is None or channel.message_encoding != "cdr":
                    warn(f"{channel.topic}: skipped a message without a ROS 2 CDR schema")
                    continue
                if schema.id not in types:
                    definition = schema.data.decode()
                    if schema.encoding == "ros2msg":
                        store.register(get_types_from_msg(definition, schema.name))
                    elif schema.encoding == "ros2idl":
                        store.register(get_types_from_idl(definition))
                    else:
                        raise ValueError(f"{channel.topic}: unsupported schema encoding {schema.encoding}")
                    types[schema.id] = schema.name
                try:
                    message = store.deserialize_cdr(record.data, types[schema.id])
                except (AssertionError, SerdeError, StructError, ValueError) as exc:
                    warn(f"{path.name}: skipped unreadable {channel.topic} message ({exc})")
                    continue
                yield Sample(record.log_time, channel.topic, message)


def constant_name(message, prefix, value):
    for name, constant in vars(type(message)).items():
        if name.startswith(prefix) and constant == value:
            return name.removeprefix(prefix)
    return str(value)


def arm_time(vehicle, sync):
    previous = None
    for sample in vehicle:
        msg = sample.message
        if msg.arming_state != msg.ARMING_STATE_ARMED:
            previous = msg
            continue
        if msg.armed_time and sync:
            nearest = min(sync, key=lambda item: abs(item.recorded_ns - sample.recorded_ns))
            # PX4 v1.15 adjusts the DDS timestamp but leaves armed_time on its boot clock.
            aligned_us = msg.armed_time - nearest.message.estimated_offset
            if 0 < aligned_us <= msg.timestamp and (
                previous is None or aligned_us >= previous.timestamp
            ):
                return aligned_us * 1_000, "PX4 arming time (DDS clock offset)"
        if previous is not None and 0 < previous.timestamp <= msg.armed_time <= msg.timestamp:
            return msg.armed_time * 1_000, "PX4 arming time (boot-clock timestamps)"
        return msg.timestamp * 1_000, "first recorded armed sample (approximate)"
    return None, None


def px4_time(recorded_ns, anchors):
    if not anchors:
        return recorded_ns
    position = bisect_right(anchors, (recorded_ns, float("inf")))
    if position == 0 or position == len(anchors):
        recorded, px4 = anchors[0 if position == 0 else -1]
        return px4 + recorded_ns - recorded
    before, before_px4 = anchors[position - 1]
    after, after_px4 = anchors[position]
    return before_px4 + (recorded_ns - before) * (after_px4 - before_px4) // (after - before)


def json_description(topic, message):
    data = json.loads(message.data)
    if topic == STATUS:
        base = f"{data['severity']} {data['state']}"
        return f"{base} | {data['reason']}" if data.get("reason") else base
    if data["success"]:
        return "PASS"
    checks = data.get("failed_checks")
    return "FAIL | " + ("; ".join(checks) if checks else "failed check details unavailable")


def timeline(samples):
    vehicle = [s for s in samples if s.topic == VEHICLE and s.message.timestamp > 0]
    sync = [s for s in samples if s.topic == SYNC
            and s.message.source_protocol == s.message.SOURCE_PROTOCOL_DDS]
    origin, reference = arm_time(vehicle, sync)
    anchors = [(s.recorded_ns, s.message.timestamp * 1_000) for s in vehicle] if origin is not None else []
    prior = None
    first_arm = True
    events = []
    for stamp, topic, msg in samples:
        if topic == SYNC:
            continue
        when = px4_time(stamp, anchors)
        if anchors and topic in {VEHICLE, ACK} and msg.timestamp:
            when = msg.timestamp * 1_000
        if topic == VEHICLE:
            if prior is None or msg.arming_state != prior.arming_state:
                arming = constant_name(msg, "ARMING_STATE_", msg.arming_state)
                arm_event = when
                if msg.arming_state == msg.ARMING_STATE_ARMED and first_arm:
                    if origin is not None:
                        arm_event = origin
                    first_arm = False
                events.append((arm_event, "PX4 ARM", arming))
            if prior is None or msg.nav_state != prior.nav_state:
                mode = constant_name(msg, "NAVIGATION_STATE_", msg.nav_state)
                events.append((when, "PX4 MODE", mode))
            prior = msg
        elif topic == ACK:
            result = constant_name(msg, "VEHICLE_CMD_RESULT_", msg.result)
            if result not in {"ACCEPTED", "IN_PROGRESS"}:
                events.append((when, "PX4 ACK", f"command {msg.command} {result} "
                               f"(result_param1={msg.result_param1}, result_param2={msg.result_param2})"))
        elif topic in {STATUS, PREFLIGHT}:
            try:
                description = json_description(topic, msg)
            except (ValueError, KeyError, TypeError) as exc:
                warn(f"skipped invalid {topic} message ({exc})")
                continue
            events.append((when, "AUTONOMY" if topic == STATUS else "PREFLIGHT", description))

    events.sort(key=lambda event: event[0])
    if origin is None and events:
        origin = events[0][0]
        reference = "first recorded event (no PX4 arming sample)"
    return events, origin, reference


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag", type=Path, help="MCAP file, rosbag directory, or copied flight directory")
    args = parser.parse_args()
    try:
        samples = sorted(
            (sample for file in bag_files(args.bag) for sample in read_samples(file)),
            key=lambda sample: sample.recorded_ns,
        )
    except (OSError, ValueError, TypesysError) as exc:
        parser.exit(1, f"error: {exc}\n")
    events, origin, reference = timeline(samples)
    if not events:
        parser.exit(1, "error: no timeline events could be read\n")
    missing = TOPICS - {SYNC} - {sample.topic for sample in samples}
    if missing:
        warn("no messages captured on " + ", ".join(sorted(missing)))
    print(f"T+0: {reference}")
    for stamp, source, text in events:
        print(f"{(stamp - origin) / 1_000_000_000:+10.3f}s  {source:<9}  {text}")


if __name__ == "__main__":
    main()
