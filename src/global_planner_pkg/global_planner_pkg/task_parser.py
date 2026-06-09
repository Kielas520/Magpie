"""VLM JSON task parser."""

import json
from typing import Any


def parse_task_json(json_str: str) -> tuple[list[list], dict[str, Any], str | None]:
    """Parse VLM task JSON string.

    Returns (acts, objs, error).
    acts: e.g. [["moveTo", "red_cup"], ["grip"], ["release"]]
    objs: e.g. {"red_cup": [248, 497, 383, 912], ...}
    """
    try:
        data = json.loads(json_str)
    except json.JSONDecodeError as e:
        return [], {}, f"JSON parse error: {e}"
    if not isinstance(data, dict):
        return [], {}, "JSON root is not a dict"

    acts = data.get("acts", [])
    objs = data.get("objs", {})
    if not isinstance(acts, list):
        return [], {}, "'acts' is not a list"

    for i, act in enumerate(acts):
        if not isinstance(act, list) or len(act) < 1:
            return [], {}, f"acts[{i}] invalid: {act}"

    return acts, objs, None


def validate_act(action_type: str) -> bool:
    return action_type in ("moveTo", "grip", "release")
