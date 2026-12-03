import ast
import json
from enum import Enum
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock


class MissionState(Enum):
    HOLD = "HOLD"
    ABORT = "ABORT"


def load_methods():
    path = (
        Path(__file__).resolve().parents[1]
        / "navigation"
        / "mission_node.py"
    )
    tree = ast.parse(path.read_text())

    methods = [
        node for node in ast.walk(tree)
        if isinstance(node, ast.FunctionDef)
        and node.name in {
            "_publish_status", "_transition"
        }
    ]

    namespace = {
        "json": json,
        "String": SimpleNamespace,
        "MissionState": MissionState,
    }

    exec(
        compile(
            ast.Module(body=methods, type_ignores=[]),
            str(path),
            "exec",
        ),
        namespace,
    )
    return namespace


def test_hold_reason_update_preserves_timer():
    methods = load_methods()

    node = SimpleNamespace(
        state=MissionState.HOLD,
        state_started=100.0,
        hold_point=(1.0, 2.0, 3.0),
        status_pub=Mock(),
        _invalidate_start_authorization=Mock(),
        _now=Mock(return_value=150.0),
    )

    node._publish_status = lambda reason="", warning=False: (
        methods["_publish_status"](node, reason, warning)
    )

    transition = methods["_transition"]

    transition(node, MissionState.HOLD, "obstacle detected")
    transition(node, MissionState.HOLD, "required sensor data stale")
    transition(node, MissionState.HOLD, "required sensor data stale")

    messages = [
        json.loads(call.args[0].data)
        for call in node.status_pub.publish.call_args_list
    ]

    assert len(messages) == 2
    assert messages[0]["reason"] == "obstacle detected"
    assert messages[1]["reason"] == "required sensor data stale"
    assert all(m["state"] == "HOLD" for m in messages)
    assert all(m["severity"] == "WARNING" for m in messages)

    assert node.state_started == 100.0
    assert node.hold_point == (1.0, 2.0, 3.0)

    node._invalidate_start_authorization.assert_not_called()
    node._now.assert_not_called()
