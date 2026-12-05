"""Safe high-level pose suggestions from a local Ollama-compatible model.

The model is never allowed to emit panel buttons or joint commands. It returns
partial FANUC WORLD pose values, which the existing planner and verification
flow handle after the user reviews them.
"""
from __future__ import annotations

import json
import os
import re
from typing import Dict, Mapping, Optional
from urllib.error import HTTPError, URLError
from urllib.request import Request, urlopen

AXES = ("X", "Y", "Z", "Xa", "Ya", "Za")
DEFAULT_URL = "http://127.0.0.1:11434/api/chat"
DEFAULT_MODEL = "qwen2.5:7b-instruct"


class AIControlError(RuntimeError):
    """Raised when a model request or response cannot be safely used."""


def _json_object(text: str) -> Mapping[str, object]:
    text = text.strip()
    try:
        value = json.loads(text)
    except json.JSONDecodeError:
        match = re.search(r"\{.*\}", text, re.DOTALL)
        if not match:
            raise AIControlError("The model did not return a JSON object.") from None
        try:
            value = json.loads(match.group(0))
        except json.JSONDecodeError as exc:
            raise AIControlError("The model returned invalid JSON.") from exc
    if not isinstance(value, dict):
        raise AIControlError("The model response must be a JSON object.")
    return value


def parse_pose_response(text: str) -> Dict[str, float]:
    """Extract and validate a partial pose from a model response."""
    data = _json_object(text)
    pose = data.get("pose", data)
    if isinstance(pose, list):
        if len(pose) != 6:
            raise AIControlError("A pose list must contain exactly six values.")
        pose = dict(zip(AXES, pose))
    if not isinstance(pose, dict):
        raise AIControlError("The response must contain a 'pose' object.")
    result = {}
    for axis, value in pose.items():
        if axis not in AXES:
            continue
        if isinstance(value, bool):
            raise AIControlError(f"{axis} must be a number.")
        try:
            number = float(value)
        except (TypeError, ValueError) as exc:
            raise AIControlError(f"{axis} must be a number.") from exc
        if not (-100000.0 < number < 100000.0):
            raise AIControlError(f"{axis} is outside the safe input range.")
        result[axis] = number
    if not result:
        raise AIControlError("The model did not provide any recognised pose axes.")
    return result


def suggest_pose(prompt: str, current_pose: Optional[Mapping[str, float]] = None,
                 *, url: Optional[str] = None, model: Optional[str] = None,
                 timeout: float = 30.0) -> Dict[str, float]:
    """Ask a local Ollama-compatible model for a partial target pose."""
    if not prompt.strip():
        raise AIControlError("Describe the desired robot pose first.")
    current = {axis: float(current_pose[axis]) for axis in AXES
               if current_pose is not None and axis in current_pose}
    system = (
        "You are a robot pose assistant. Return JSON only, in the form "
        '{"pose":{"X":number,"Y":number,"Z":number,"Xa":number,"Ya":number,"Za":number}}. '
        "Use FANUC WORLD coordinates: X/Y/Z are inches and Xa/Ya/Za are degrees. "
        "Only include axes you can determine. Never return buttons, joint angles, "
        "code, or explanations."
    )
    user = json.dumps({"request": prompt, "current_pose": current}, separators=(",", ":"))
    payload = {
        "model": model or os.environ.get("R08_AI_MODEL", DEFAULT_MODEL),
        "stream": False,
        "format": "json",
        "messages": [{"role": "system", "content": system},
                     {"role": "user", "content": user}],
    }
    request = Request(
        url or os.environ.get("R08_AI_URL", DEFAULT_URL),
        data=json.dumps(payload).encode("utf-8"),
        headers={"Content-Type": "application/json"},
        method="POST",
    )
    try:
        with urlopen(request, timeout=timeout) as response:
            body = json.loads(response.read().decode("utf-8"))
    except HTTPError as exc:
        raise AIControlError(f"AI server returned HTTP {exc.code}.") from exc
    except (URLError, TimeoutError, OSError) as exc:
        raise AIControlError("Could not reach the local AI server. Is Ollama running?") from exc
    except (UnicodeDecodeError, json.JSONDecodeError) as exc:
        raise AIControlError("The AI server returned an invalid response.") from exc
    try:
        content = body["message"]["content"]
    except (KeyError, TypeError) as exc:
        raise AIControlError("The AI server response has no message content.") from exc
    if not isinstance(content, str):
        raise AIControlError("The AI server message content is not text.")
    return parse_pose_response(content)
