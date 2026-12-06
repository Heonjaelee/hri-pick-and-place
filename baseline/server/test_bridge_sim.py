"""baseline_server.RobotBridge 를 ROS 없이 가짜 팔(명령을 즉시 따라가는 시뮬레이터)로 돌려 본다.  실행: ~/ugrp2026/envs/ugrp_hri/bin/python baseline/server/test_bridge_sim.py"""
import sys, time, threading, types, importlib.util, math, pathlib
_HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(_HERE.parents[1] / "tools"))
sys.modules["video_stream"] = types.SimpleNamespace(CameraSource=object)
spec = importlib.util.spec_from_file_location("bs", str(_HERE / "baseline_server.py"))
bs = importlib.util.module_from_spec(spec); sys.modules["bs"] = bs; spec.loader.exec_module(bs)
import numpy as np
import kinematics as K
from board_robot_calib import StopRequested
Cmd = bs.Cmd

class FakeMsg:
    def __init__(self): self.name = []; self.position = []; self.velocity = []

class FakeRobot:
    def __init__(self, sim): self.sim = sim; self.stop_event = None
    def xyz(self): return self.sim.xyz()
    def spin(self, s): time.sleep(min(s, 0.001))
    def move(self, x, y, z, yaw, grip, timeout=0): self.sim.moves.append((x, y, z, yaw, grip)); return (x, y, z)

class Sim:
    """published joint targets → (optionally) applied to q_meas instantly."""
    def __init__(self, b): self.b = b; self.follow = True; self.pub = []; self.moves = []
    def xyz(self):
        q = self.b.q_meas
        if q is None: return None
        p = K.fk(q)[:3, 3] / 1000.0
        return (float(p[0]), float(p[1]), float(p[2]))
    def publish(self, m):
        self.pub.append(list(m.position) + [m.velocity[6]])
        if self.follow:
            self.b.q_meas = list(m.position[:6])
            self.b.grip_meas = float(m.position[6])

def make_bridge(q0, grip_meas=0.025, execute=True):
    b = bs.RobotBridge.__new__(bs.RobotBridge)
    b.np, b.K = np, K
    sim = Sim(b); b.robot = FakeRobot(sim); b.joint_pub = sim; b.JointState = FakeMsg
    b.q_meas = list(q0); b.grip_meas = None; b.grip = None
    b.execute = execute; b.ctrl = "joint"; b.joint_speed = 20; b.speed = 0.020; b.dt = 1 / 30
    b.home_mm = bs.HOME_MM; b.yaw_rate = math.radians(30.0); b.yaw = bs.TOP_DOWN_YAW
    b.pitch_rate = math.radians(30.0); b.pitch = 0.0
    b.yaw_button = False; b.yaw_dir = 1.0; b.target = None; b.q_cmd = None; b.stop_latched = False
    b.stop_evt = threading.Event(); b.robot.stop_event = b.stop_evt
    b.lock = threading.Lock(); b.cmd = Cmd(); b.cmd_t = 0.0; b.stale = 0; b.sent = 0; b.ik_fail = 0
    b.homing = False; b.home_request = False; b.home_count = 0; b._last_home_tap = 0.0; b._prev_home_btn = False
    b.state = "no_pose"; b.alive = True
    msg = FakeMsg(); msg.position = list(q0) + [grip_meas]; b._on_joints(msg)
    return b, sim

def run(b, cmd, ticks, hold_cmd=True):
    """run the loop thread for `ticks` ticks while re-sending cmd each tick (or not: stale test)."""
    b.alive = True
    th = threading.Thread(target=b._loop, daemon=True); th.start()
    for _ in range(ticks):
        if hold_cmd: b.update(cmd)
        time.sleep(b.dt)
    b.alive = False; th.join(2.0)

def deg(r): return round(math.degrees(r), 2)

# ── HOME joints ──
q_home, ok = K.ik(K.pose(250, 0, 205, yaw=math.pi / 2), np.radians([0, 60, -60, 0, 60, 0]), iters=300)
assert ok, "no IK for HOME"
print("HOME q(deg)", np.degrees(q_home).round(1), "xyz", np.round(K.fk(q_home)[:3, 3], 1))

# 1. grip init + engage keeps command width; fwd moves +x
b, sim = make_bridge(q_home)
assert abs(b.grip - 0.025) < 1e-9, b.grip
x0 = sim.xyz()
run(b, Cmd(deadman=True, fwd=1.0, valid=True), 30)
x1 = sim.xyz()
print(f"1. fwd 1 s: dx={1000*(x1[0]-x0[0]):.1f} mm (expect ~20) grip cmd {b.grip} (expect 0.025 kept) state {b.state} ikfail {b.ik_fail}")
assert 15 < 1000 * (x1[0] - x0[0]) < 25 and abs(b.grip - 0.025) < 1e-9

# 2. release deadman → one hold publish, idle
n = len(sim.pub); run(b, Cmd(deadman=False, valid=True), 3)
print(f"2. release: hold publishes {len(sim.pub)-n} (expect 1), target {b.target}, state {b.state}")
assert len(sim.pub) - n == 1 and b.target is None

# 3. yaw CCW through 180° (atan2 wrap point) and on to the joint-6 limit (~300°); re-engage must never freeze
run(b, Cmd(deadman=True, yaw=+1.0, valid=True), 110)   # 3.6 s at 30°/s → ~200°
print(f"3a. yaw after CCW push: {deg(b.yaw)} (expect ~200) ikfail {b.ik_fail} measured {deg(b.measured_yaw())} (atan2 negative)")
assert 190 < deg(b.yaw) < 210 and b.ik_fail == 0
run(b, Cmd(deadman=False, valid=True), 2)
n = len(sim.pub); f0 = b.ik_fail
run(b, Cmd(deadman=True, fwd=-1.0, valid=True), 30)     # re-engage past the wrap point
print(f"3b. re-engage at {deg(b.yaw)}: publishes {len(sim.pub)-n} (expect ~30) ikfail +{b.ik_fail-f0} (expect 0)")
assert len(sim.pub) - n >= 25 and b.ik_fail - f0 == 0 and 190 < deg(b.yaw) < 210
run(b, Cmd(deadman=True, yaw=+1.0, valid=True), 240)   # 8 s more → joint-6 limit
print(f"3c. CCW until pinned: yaw {deg(b.yaw)} (expect ~300, joint 6 = -120°) j6 {deg(b.q_meas[5])} ikfail {b.ik_fail}")
assert 290 < deg(b.yaw) < 305
run(b, Cmd(deadman=False, valid=True), 2)
b.q_meas[5] -= 0.002   # tracking error: joint 6 a hair beyond its limit
n = len(sim.pub); f0 = b.ik_fail
run(b, Cmd(deadman=True, fwd=-1.0, valid=True), 30)
print(f"3d. re-engage beyond limit: yaw {deg(b.yaw)} publishes {len(sim.pub)-n} (expect ~30) ikfail +{b.ik_fail-f0} (expect 0) state {b.state}")
assert len(sim.pub) - n >= 25 and b.ik_fail - f0 == 0

# 4. yaw CW: joint-6 limit before the software clamp → translation must still work while stick pinned
b, sim = make_bridge(q_home)
run(b, Cmd(deadman=True, yaw=-1.0, valid=True), 150)   # 5 s → would be 90-150 = -60 → clamped lo=0 / j6 limit ~60°
y0 = deg(b.yaw); x0 = sim.xyz(); f0 = b.ik_fail
run(b, Cmd(deadman=True, yaw=-1.0, fwd=1.0, valid=True), 30)
x1 = sim.xyz()
print(f"4. yaw pinned at {y0}→{deg(b.yaw)}, fwd while pinned: dx={1000*(x1[0]-x0[0]):.1f} mm (expect ~20) ikfail +{b.ik_fail-f0}")
assert 15 < 1000 * (x1[0] - x0[0]) < 25

# 5. lead cap: arm does not follow → target leads ≤ 15 mm, then release → hold at measured
b, sim = make_bridge(q_home); sim.follow = False
run(b, Cmd(deadman=True, fwd=1.0, valid=True), 60)
lead = 1000 * math.dist(b.target, sim.xyz())
print(f"5. blocked arm 2 s: lead {lead:.1f} mm (expect ≤ 15.1)")
assert lead <= 15.1

# 6. stop latch: Y → stopped; keep deadman → still latched; stale → still latched; real release → cleared
b, sim = make_bridge(q_home)
run(b, Cmd(deadman=True, stop=True, valid=True), 3)
s1 = b.state
run(b, Cmd(deadman=True, fwd=1.0, valid=True), 10); n = len(sim.pub)
s2, l2 = b.state, b.stop_latched
run(b, Cmd(), 12, hold_cmd=False)   # no packets 0.4 s → stale
s3, l3 = b.state, b.stop_latched
run(b, Cmd(deadman=False, valid=True), 2)
l4 = b.stop_latched
print(f"6. stop: {s1} → deadman held: {s2} latched {l2} (no motion pubs {len(sim.pub)-n}) → stale: {s3} latched {l3} (expect True) → released: latched {l4} (expect False)")
assert s1 == "stopped" and l2 and l3 and not l4

# 7. bounds: start below Z_MIN → can go up, not further down; engage does not hop
q_low, ok = K.ik(K.pose(250, 0, 140, yaw=math.pi / 2), q_home, iters=300); assert ok
b, sim = make_bridge(q_low); z0 = sim.xyz()[2]
run(b, Cmd(deadman=True, up=-1.0, valid=True), 15); z1 = sim.xyz()[2]
run(b, Cmd(deadman=True, up=+1.0, valid=True), 30); z2 = sim.xyz()[2]
print(f"7. below Z_MIN: z {1000*z0:.1f} → down 0.5 s {1000*z1:.1f} (expect unchanged) → up 1 s {1000*z2:.1f} (expect +20)")
assert abs(z1 - z0) < 0.0005 and 0.015 < z2 - z0 < 0.025

# 8. inner radius clamp while engaged: push -x from HOME for a long time → r stays ≥ 0.21
b, sim = make_bridge(q_home)
run(b, Cmd(deadman=True, fwd=-1.0, valid=True), 90)   # 3 s → 60 mm → r 190 would violate
r = math.hypot(*sim.xyz()[:2])
print(f"8. -x 3 s from HOME: r={1000*r:.1f} mm (expect ≥ {1000*(bs.MIN_RADIUS_M+0.010)-1:.0f}) state {b.state}")
assert r >= bs.MIN_RADIUS_M + 0.010 - 0.001

# 9. _go_zero abort on stop
b, sim = make_bridge(q_home); b.stop_evt.set(); n = len(sim.pub)
try:
    b._go_zero(bs.GRIP_OPEN); print("9. FAIL no StopRequested")
except StopRequested:
    print(f"9. _go_zero aborted by stop: hold publish {len(sim.pub)-n} (expect ≥1, last = q_meas)")
    assert len(sim.pub) - n >= 1 and sim.pub[-1][:6] == list(b.q_meas)

# 10. per-connection tap delta semantics in update(): delta 2 in one packet counts once
b, sim = make_bridge(q_home)
b.update(Cmd(deadman=True, home_taps=2)); print("10. delta 2 in one packet → home_request", b.home_request, "(expect False)")
assert not b.home_request
time.sleep(0.1); b.update(Cmd(deadman=True, home_taps=1)); print("    then delta 1 after 0.1 s →", b.home_request, "(expect True)")
assert b.home_request
# 11. pitch: left stick fwd 1 s → +30°, position unchanged, ikfail 0; keep pushing → clamps at ≤45° / joint limit, translation still works
b, sim = make_bridge(q_home); x0 = sim.xyz()
run(b, Cmd(deadman=True, pitch=+1.0, valid=True), 30)
p1 = deg(b.pitch); x1 = sim.xyz(); mp = deg(b.measured_pitch())
print(f"11a. pitch 1 s: cmd {p1}° (expect ~30) measured {mp}° moved {1000*math.dist(x0, x1):.1f} mm (expect ~0) ikfail {b.ik_fail}")
assert 25 < p1 < 35 and abs(mp - p1) < 1.0 and 1000 * math.dist(x0, x1) < 1.0 and b.ik_fail == 0
run(b, Cmd(deadman=True, pitch=+1.0, valid=True), 60); p2 = deg(b.pitch); f0 = b.ik_fail
run(b, Cmd(deadman=True, pitch=+1.0, fwd=1.0, valid=True), 30); x2 = sim.xyz()
print(f"11b. pinned at {p2}° (≤45), fwd while pinned: dx={1000*(x2[0]-x1[0]):.1f} mm (expect ~20)")
assert p2 <= 45.01 and 15 < 1000 * (x2[0] - x1[0]) < 25
run(b, Cmd(deadman=False, valid=True), 2); n = len(sim.pub); f0 = b.ik_fail
run(b, Cmd(deadman=True, pitch=-1.0, valid=True), 30)
print(f"11c. re-engage keeps pitch then back: {deg(b.pitch)}° (expect {p2:.0f}-30) ikfail +{b.ik_fail-f0} (expect 0)")
assert abs(deg(b.pitch) - (p2 - 30)) < 3 and b.ik_fail - f0 == 0
print("ALL SIM TESTS PASSED")
