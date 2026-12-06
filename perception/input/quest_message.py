from __future__ import annotations

import json
from dataclasses import dataclass, field
from enum import Enum
from typing import Any

MESSAGE_TYPE = "interaction_input"
PROTOCOL_VERSION = 1


class Gesture(str, Enum):
    """Commands the headset can raise. NONE is the resting state."""

    NONE = "NONE"
    EXECUTE = "EXECUTE"
    CANCEL = "CANCEL"
    E_STOP = "E_STOP"
    RESET = "RESET"


class MessageError(ValueError):
    """Raised when a packet cannot be trusted enough to act on."""


def _uv(value: Any, field: str) -> tuple[float, float]:
    if not isinstance(value, (list, tuple)) or len(value) != 2:
        raise MessageError(f"{field} must be a two-element array")
    try:
        u, v = float(value[0]), float(value[1])
    except (TypeError, ValueError) as exc:
        raise MessageError(f"{field} must contain numbers") from exc
    if u != u or v != v:  # NaN
        raise MessageError(f"{field} must not be NaN")
    if not (0.0 <= u <= 1.0 and 0.0 <= v <= 1.0):
        raise MessageError(f"{field} out of range: ({u}, {v})")
    return u, v


def _bool(value: Any, field: str) -> bool:
    if not isinstance(value, bool):
        raise MessageError(f"{field} must be a boolean")
    return value


@dataclass(frozen=True)
class QuestMessage:
    """One frame of headset input.

    UV convention: (0, 0) is the TOP-LEFT of the camera image the operator sees,
    u grows right and v grows down. This matches OpenCV pixel order, so the
    adapter multiplies by width/height with no axis flip. Unity's own UI origin
    is bottom-left, so ``QuestSender.cs`` flips v before sending; that flip lives
    on the headset side and must not be repeated here.
    """

    session_id: str
    frame_id: int
    timestamp: float
    gaze_uv: tuple[float, float]
    hand_uv: tuple[float, float]
    gaze_valid: bool
    hand_valid: bool
    gesture: Gesture
    extras: dict | None = field(default=None, compare=False)

    @classmethod
    def from_dict(cls, payload: dict[str, Any]) -> "QuestMessage":
        if not isinstance(payload, dict):
            raise MessageError("payload must be a JSON object")

        kind = payload.get("type")
        if kind != MESSAGE_TYPE:
            raise MessageError(f"unexpected type: {kind!r}")

        session_id = payload.get("session_id")
        if not isinstance(session_id, str) or not session_id:
            raise MessageError("session_id must be a non-empty string")

        frame_id = payload.get("frame_id")
        if not isinstance(frame_id, int) or isinstance(frame_id, bool) or frame_id < 0:
            raise MessageError("frame_id must be a non-negative integer")

        timestamp = payload.get("timestamp")
        if not isinstance(timestamp, (int, float)) or isinstance(timestamp, bool):
            raise MessageError("timestamp must be a number")
        timestamp = float(timestamp)
        if timestamp != timestamp:
            raise MessageError("timestamp must not be NaN")

        raw_gesture = payload.get("gesture", Gesture.NONE.value)
        try:
            gesture = Gesture(raw_gesture)
        except ValueError as exc:
            raise MessageError(f"unknown gesture: {raw_gesture!r}") from exc

        return cls(
            session_id=session_id,
            frame_id=frame_id,
            timestamp=timestamp,
            gaze_uv=_uv(payload.get("gaze_uv"), "gaze_uv"),
            hand_uv=_uv(payload.get("hand_uv"), "hand_uv"),
            gaze_valid=_bool(payload.get("gaze_valid"), "gaze_valid"),
            hand_valid=_bool(payload.get("hand_valid"), "hand_valid"),
            gesture=gesture,
        )

    @classmethod
    def from_json(cls, text: str | bytes) -> "QuestMessage":
        try:
            payload = json.loads(text)
        except (json.JSONDecodeError, TypeError) as exc:
            raise MessageError(f"invalid JSON: {exc}") from exc
        return cls.from_dict(payload)

    def to_dict(self) -> dict[str, Any]:
        return {
            "type": MESSAGE_TYPE,
            "session_id": self.session_id,
            "frame_id": self.frame_id,
            "timestamp": self.timestamp,
            "gaze_uv": list(self.gaze_uv),
            "hand_uv": list(self.hand_uv),
            "gaze_valid": self.gaze_valid,
            "hand_valid": self.hand_valid,
            "gesture": self.gesture.value,
        }

    def to_json(self) -> str:
        return json.dumps(self.to_dict())


# -- 이전 Unity 앱(Hri_Quest) 호환 ------------------------------------------------
#
# 옛 QuestSender.cs 는 {gaze_x, gaze_y, gesture, confidence} 만 보낸다.
#   - UV 규약은 새 형식과 같다 (좌상단 원점, v 뒤집기 완료)
#   - 시선이 불안정하거나 화면 밖이면 정확히 (0.5, 0.5) 를 보낸다 → 무효로 간주
#   - 손 위치, frame 번호, 시각이 없다 → 수신 측에서 채운다
#   - 제스처는 GestureClassifier 6종 이름이다

LEGACY_GESTURE_MAP: dict[str, Gesture] = {
    "Pinch": Gesture.EXECUTE,
    "Victory": Gesture.CANCEL,
    "Thumb_Down": Gesture.E_STOP,
    "Closed_Fist": Gesture.RESET,
    "Open_Palm": Gesture.NONE,
    "Pointing_Up": Gesture.NONE,     # 조준 자세 — 명령이 아니다
}
LEGACY_MIN_GESTURE_CONFIDENCE = 0.5


def is_legacy_payload(payload: Any) -> bool:
    return isinstance(payload, dict) and "gaze_x" in payload and "type" not in payload


def from_legacy_dict(
    payload: dict[str, Any],
    frame_id: int,
    timestamp: float,
    session_id: str = "legacy",
) -> QuestMessage:
    try:
        u = float(payload["gaze_x"])
        v = float(payload["gaze_y"])
    except (KeyError, TypeError, ValueError) as exc:
        raise MessageError(f"legacy packet missing gaze: {exc}") from exc
    if u != u or v != v:
        raise MessageError("legacy gaze is NaN")
    u = min(1.0, max(0.0, u))
    v = min(1.0, max(0.0, v))
    # 옛 앱은 무효일 때 (0.5, 0.5), 화면 밖일 때 가장자리로 clamp 해서 보낸다.
    gaze_valid = not (u == 0.5 and v == 0.5) and 0.0 < u < 1.0 and 0.0 < v < 1.0

    raw = payload.get("gesture", "Open_Palm")
    try:
        confidence = float(payload.get("confidence", 0.0))
    except (TypeError, ValueError):
        confidence = 0.0
    gesture = LEGACY_GESTURE_MAP.get(raw, Gesture.NONE)
    if confidence < LEGACY_MIN_GESTURE_CONFIDENCE:
        gesture = Gesture.NONE

    return QuestMessage(
        session_id=session_id,
        frame_id=frame_id,
        timestamp=timestamp,
        gaze_uv=(u, v),
        hand_uv=(0.5, 0.5),
        gaze_valid=gaze_valid,
        hand_valid=False,
        gesture=gesture,
    )


# -- 다른 PC에서 빌드한 Hri_Quest 앱 (2026-09-08) 의 "tracking" 형식 ----------------
#
# {"type":"tracking","sequence":..,"timestamp_ms":..,
#  "head_valid","head_on_video","head_x","head_y",
#  "hand_valid","pointer_valid","hand_on_video","hand_x","hand_y",
#  "aligned","alignment_distance","dwell_progress","interaction_state","selection_id",
#  "hand_tracking_confidence","active_labels":[Paper,Rock,Scissors],"active_values":[..],
#  "active_seconds":[..]}
#
# 앱이 위치를 못 잡으면 (0.5, 0.5) 를 보내고 *_valid / *_on_video 를 false 로 준다.
# 제스처 → 명령 대응은 앱에 정해져 있지 않아 기본은 아무것도 연결하지 않는다.

TRACKING_TYPE = "tracking"


def is_tracking_payload(payload: Any) -> bool:
    return isinstance(payload, dict) and payload.get("type") == TRACKING_TYPE


def parse_gesture_map(spec: str | None) -> dict[str, Gesture]:
    """'Rock=EXECUTE,Scissors=CANCEL' → {'Rock': Gesture.EXECUTE, ...}"""
    out: dict[str, Gesture] = {}
    for part in (spec or "").split(","):
        part = part.strip()
        if not part:
            continue
        name, _, cmd = part.partition("=")
        out[name.strip()] = Gesture(cmd.strip().upper())
    return out


def _clamp01(v: Any, field_name: str) -> float:
    try:
        f = float(v)
    except (TypeError, ValueError) as exc:
        raise MessageError(f"{field_name} must be a number") from exc
    if f != f:
        raise MessageError(f"{field_name} is NaN")
    return min(1.0, max(0.0, f))


def from_tracking_dict(payload: dict[str, Any], gesture_map: dict[str, Gesture] | None = None,
                       session_id: str = "tracking") -> QuestMessage:
    try:
        seq = int(payload["sequence"])
        ts = float(payload["timestamp_ms"]) / 1000.0
    except (KeyError, TypeError, ValueError) as exc:
        raise MessageError(f"tracking packet missing sequence/timestamp: {exc}") from exc

    head = (_clamp01(payload.get("head_x", 0.5), "head_x"), _clamp01(payload.get("head_y", 0.5), "head_y"))
    hand = (_clamp01(payload.get("hand_x", 0.5), "hand_x"), _clamp01(payload.get("hand_y", 0.5), "hand_y"))
    gaze_valid = bool(payload.get("head_valid")) and bool(payload.get("head_on_video"))
    hand_valid = (bool(payload.get("hand_valid")) and bool(payload.get("pointer_valid", True))
                  and bool(payload.get("hand_on_video")))

    gesture = Gesture.NONE
    labels = payload.get("active_labels") or []
    values = payload.get("active_values") or []
    active = [str(l) for l, v in zip(labels, values) if v]
    secs = payload.get("active_seconds") or []
    active_sec = {str(l): float(s) for l, v, s in zip(labels, values, secs) if v
                  and isinstance(s, (int, float)) and not isinstance(s, bool)}
    for name in active:
        if gesture_map and name in gesture_map:
            gesture = gesture_map[name]
            break

    extras = {
        "state": payload.get("interaction_state"),
        "dwell": payload.get("dwell_progress"),
        "aligned": payload.get("aligned"),
        "align_dist": payload.get("alignment_distance"),
        "selection_id": payload.get("selection_id"),
        "hand_conf": payload.get("hand_tracking_confidence"),
        "active": active,
        "active_sec": active_sec,
    }
    return QuestMessage(session_id=session_id, frame_id=seq, timestamp=ts,
                        gaze_uv=head, hand_uv=hand, gaze_valid=gaze_valid,
                        hand_valid=hand_valid, gesture=gesture, extras=extras)
