#!/usr/bin/env python3
"""관절·말단·그리퍼 기록기 (2026-11-10). 두 시스템 모두 같은 방식으로 기록하려고 서버와 따로 돈다.

/joint_states_single (관절 6개 rad + 그리퍼), /joint_states_feedback (그리퍼 실제 폭), /end_pose 를
받는 대로 PC 시각과 함께 남긴다. 시도 구분은 채점 단계에서 시각으로 한다 (runner 의 t_start·t_end).
드라이버의 rad 환산은 0.017444 (π/180 대신) — 원시값 그대로 남기고 보정은 채점에서 한다.

    source scripts/piper_env.sh && python -m experiment.joint_logger
결과: results/experiment/joints_<시각>.jsonl
"""
from __future__ import annotations

import json
import pathlib
import sys
import time

ROOT = pathlib.Path(__file__).resolve().parent.parent


def main() -> int:
    import rclpy
    from rclpy.node import Node
    from geometry_msgs.msg import Pose
    from sensor_msgs.msg import JointState

    out = ROOT / f"results/experiment/joints_{time.strftime('%Y%m%d_%H%M%S')}.jsonl"
    out.parent.mkdir(parents=True, exist_ok=True)
    fh = open(out, "a", encoding="utf-8")
    counts = {"q": 0, "fb": 0, "pose": 0}
    rclpy.init()
    node = Node("experiment_joint_logger")

    def w(kind, data):
        fh.write(json.dumps({"t": round(time.time(), 4), "k": kind, **data}) + "\n")
        counts[kind] += 1

    node.create_subscription(JointState, "/joint_states_single",
                             lambda m: w("q", {"pos": [round(v, 6) for v in m.position]}), 50)
    node.create_subscription(JointState, "/joint_states_feedback",
                             lambda m: w("fb", {"pos": [round(v, 6) for v in m.position]}), 50)
    node.create_subscription(Pose, "/end_pose", lambda m: w("pose", {
        "xyz": [round(m.position.x, 6), round(m.position.y, 6), round(m.position.z, 6)],
        "q": [round(m.orientation.x, 6), round(m.orientation.y, 6), round(m.orientation.z, 6),
              round(m.orientation.w, 6)]}), 50)
    print(f"기록: {out}  (Ctrl+C 로 끝)")
    last = time.monotonic()
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            if time.monotonic() - last > 5.0:
                fh.flush()
                last = time.monotonic()
                print(f"\r  관절 {counts['q']}  피드백 {counts['fb']}  말단 {counts['pose']}", end="", flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        fh.close()
        node.destroy_node()
        if rclpy.ok():          # Ctrl+C 면 rclpy 가 이미 종료했다 — 두 번 부르면 RCLError (2026-11-10)
            rclpy.shutdown()
    print()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
