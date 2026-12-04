import json
from pathlib import Path
import subprocess
import sys

from mcap.writer import CompressionType, Writer
from rosbags.typesys import Stores, get_typestore, get_types_from_msg

from mission_timeline import ACK, PREFLIGHT, STATUS, SYNC, VEHICLE


STRING = ("std_msgs/msg/String", "string data\n")
DEFINITIONS = {
    STATUS: STRING,
    PREFLIGHT: STRING,
    VEHICLE: ("px4_msgs/msg/VehicleStatus", """
uint64 timestamp
uint64 armed_time
uint8 arming_state
uint8 ARMING_STATE_DISARMED=1
uint8 ARMING_STATE_ARMED=2
uint8 nav_state
uint8 NAVIGATION_STATE_AUTO_LOITER=4
uint8 NAVIGATION_STATE_OFFBOARD=14
uint8 NAVIGATION_STATE_AUTO_LAND=18
"""),
    ACK: ("px4_msgs/msg/VehicleCommandAck", """
uint64 timestamp
uint32 command
uint8 result
uint8 VEHICLE_CMD_RESULT_ACCEPTED=0
uint8 VEHICLE_CMD_RESULT_DENIED=2
uint8 result_param1
int32 result_param2
"""),
    SYNC: ("px4_msgs/msg/TimesyncStatus", """
uint8 source_protocol
uint8 SOURCE_PROTOCOL_DDS=2
int64 estimated_offset
"""),
}


def write_bag(path, rows):
    store = get_typestore(Stores.ROS2_JAZZY)
    epoch_us = 1_796_342_525_000_000
    with path.open("wb") as stream:
        writer = Writer(stream, chunk_size=1, compression=CompressionType.ZSTD)
        writer.start(profile="ros2")
        schema_ids, channels = {}, {}
        for offset_us, topic, fields in rows:
            name, definition = DEFINITIONS[topic]
            if name not in schema_ids:
                store.register(get_types_from_msg(definition, name))
                schema_ids[name] = writer.register_schema(name, "ros2msg", definition.encode())
            if topic not in channels:
                channels[topic] = writer.register_channel(topic, "cdr", schema_ids[name])
            stamp = epoch_us + offset_us
            fields = dict(fields)
            if name == STRING[0]:
                fields = {"data": json.dumps(fields)}
            if topic in {VEHICLE, ACK}:
                fields["timestamp"] = stamp
            if topic == SYNC:
                fields["estimated_offset"] = 10_000_000 - epoch_us
            data = store.serialize_cdr(store.types[name](**fields), name)
            writer.add_message(channels[topic], log_time=stamp * 1_000,
                               publish_time=stamp * 1_000, data=data)
        writer.finish()


def run_timeline(bag):
    return subprocess.run(
        [sys.executable, str(Path(__file__).with_name("mission_timeline.py")), str(bag)],
        capture_output=True, text=True, check=True,
    )


def test_arming_relative_timeline_across_segments(tmp_path):
    bag = tmp_path / "flight" / "bag"
    bag.mkdir(parents=True)
    write_bag(bag / "segment_0.mcap", [
        (0, VEHICLE, {"arming_state": 1, "nav_state": 4, "armed_time": 0}),
        (100_000, PREFLIGHT, {"success": False, "failed_checks": ["GPS stale"]}),
        (300_000, PREFLIGHT, {"success": True}),
        (400_000, SYNC, {"source_protocol": 2}),
        (600_000, VEHICLE, {"arming_state": 2, "nav_state": 14, "armed_time": 10_500_000}),
        (800_000, STATUS, {"state": "HOLD", "severity": "INFO", "reason": "operator pause"}),
    ])
    write_bag(bag / "segment_1.mcap", [
        (900_000, STATUS, {"state": "NAVIGATING", "severity": "INFO"}),
        (950_000, VEHICLE, {"arming_state": 2, "nav_state": 14, "armed_time": 10_500_000}),
        (1_000_000, ACK, {"command": 176, "result": 0, "result_param1": 0, "result_param2": 0}),
        (1_100_000, ACK, {"command": 176, "result": 2, "result_param1": 1, "result_param2": 2}),
        (1_200_000, STATUS, {"state": "ABORT", "severity": "WARNING", "reason": "operator abort"}),
        (1_300_000, VEHICLE, {"arming_state": 2, "nav_state": 18, "armed_time": 10_500_000}),
    ])
    result = run_timeline(bag.parent)
    assert result.stderr == ""
    assert result.stdout.count("OFFBOARD") == 1
    assert "ACCEPTED" not in result.stdout
    events = [
        ("-0.400s", "FAIL | GPS stale"), ("-0.200s", "PASS"),
        ("+0.000s", "ARMED"), ("+0.300s", "HOLD | operator pause"),
        ("+0.400s", "NAVIGATING"), ("+0.600s", "command 176 DENIED"),
        ("+0.700s", "ABORT | operator abort"), ("+0.800s", "AUTO_LAND"),
    ]
    selected = [line for line in result.stdout.splitlines() if any(
        line.split()[0] == stamp and description in line for stamp, description in events
    )]
    assert len(selected) == len(events)
    assert all(stamp in line and description in line
               for (stamp, description), line in zip(events, selected))


def test_interrupted_mcap_keeps_earlier_events(tmp_path):
    file = tmp_path / "interrupted_0.mcap"
    write_bag(file, [
        (0, STATUS, {"state": "HOLD", "severity": "WARNING", "reason": "obstacle"}),
        (1_000_000, STATUS, {"state": "ABORT", "severity": "WARNING", "reason": "operator abort"}),
    ])
    data = file.read_bytes()
    summary_start = int.from_bytes(data[-28:-20], "little")
    assert 8 < summary_start < len(data)
    file.write_bytes(data[:summary_start - 20])
    result = run_timeline(file)
    assert "kept earlier messages" in result.stderr
    assert "first recorded event (no PX4 arming sample)" in result.stdout
    assert "HOLD | obstacle" in result.stdout
