"""Manual check of a running zmq_io plugin: request/reply service, state stream, trajectories.

Not collected by pytest (it needs xbot2 running zmq_io over tcp). Run it against a live
simulation, e.g. the headless Kyon one:

    adarl_envs/src/adarl_envs/ros/sim_xbot_mujoco.sh loco headless:=true
    python xbot2_zmq/pyxbot/tests/live_zmq_io_service.py

What it does:
- queries every service request type and checks the replies, including malformed and
  invalid requests, which must get a failure reply and leave the service working;
- sets the joint-safety filter cutoff and restores the original value;
- measures the state stream for 3 s idle and for 3 s while sending urdf/status/
  set_filter_frequency_hz requests back to back. The server-stamp gaps show whether
  serving requests delays the plugin loop; the arrival gaps also include this
  script's own scheduling;
- unless --no-commands, sends commands holding the current joint positions for 2 s
  (stiffness 500, damping 10, control mode 63) and checks they are applied;
- unless --no-commands or --no-trajectories, runs trajectories on all joints around the
  current position (amplitude <= 0.08 rad, stiffness 500, damping 10): execution with and
  without recording, zoh and linear interpolation, status/fetch, the reject/queue/preempt
  policies, cancel, the start tolerance at submit and at start, streamed commands ignored
  meanwhile, the recording budget refusal, and the state stream during a recorded trajectory.
  It assumes the default trajectory parameters (traj_max_queue 8, traj_max_recording_mb 256,
  traj_start_tolerance 0.05).

--stream-only runs only the stream measurement; it sends no malformed requests, so it can
also be run against older zmq_io versions for comparison.
"""
import argparse
import sys
import threading
import time

import numpy as np
import yaml
import zmq

from pyxbot.zmq_client import XbotZmqClient, JointsCommand, TRAJ_RECORD_GROUPS


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--remote_ip", type=str, default="localhost")
    parser.add_argument("--tcp_service_port", type=int, default=5557)
    parser.add_argument("--tcp_pub_port", type=int, default=5559)
    parser.add_argument("--tcp_cmd_port", type=int, default=5558)
    parser.add_argument("--stream-only", action="store_true",
                        help="Only measure the state stream while requests are served.")
    parser.add_argument("--no-commands", action="store_true",
                        help="Do not send joint commands nor trajectories.")
    parser.add_argument("--no-trajectories", action="store_true",
                        help="Do not run trajectories.")
    return parser.parse_args()


class Checker:
    def __init__(self):
        self.ok = True

    def __call__(self, cond, what):
        print(("PASS " if cond else "FAIL ") + what)
        self.ok &= bool(cond)

    def raises(self, fn, pattern, what):
        try:
            fn()
        except RuntimeError as e:
            self(pattern in str(e), f"{what} -> {e}")
            return
        self(False, f"{what} -> no error")


def raw_request(service_url: str, payload: str, timeout_s: float = 2.0):
    """Sends a raw string request; returns (parsed reply or "TIMEOUT", round trip in s)."""
    s = zmq.Context.instance().socket(zmq.REQ)
    s.setsockopt(zmq.LINGER, 0)
    s.setsockopt(zmq.RCVTIMEO, int(timeout_s * 1000))
    s.connect(service_url)
    t0 = time.monotonic()
    s.send_string(payload)
    try:
        resp = yaml.safe_load(s.recv_string())
    except zmq.Again:
        resp = "TIMEOUT"
    finally:
        s.close()
    return resp, time.monotonic() - t0


class StreamMonitor:
    """Records arrival time, seq and server stamp of every state message."""

    def __init__(self, state_url: str):
        self._state_url = state_url
        self._lock = threading.Lock()
        self._records = []  # (arrival time, seq, server stamp)
        self._run = True
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def _loop(self):
        s = zmq.Context.instance().socket(zmq.SUB)
        s.setsockopt(zmq.SUBSCRIBE, b"")
        s.setsockopt(zmq.RCVTIMEO, 100)
        s.connect(self._state_url)
        try:
            while self._run:
                try:
                    msg = s.recv()
                except zmq.Again:
                    continue
                seq = int(np.frombuffer(msg[:4], dtype=np.int32)[0])
                stamp = float(np.frombuffer(msg[4:12], dtype=np.float64)[0])
                with self._lock:
                    self._records.append((time.monotonic(), seq, stamp))
        finally:
            s.close()

    def report(self, t0: float, t1: float, label: str):
        with self._lock:
            rec = np.array([r for r in self._records if t0 <= r[0] <= t1])
        if len(rec) < 2:
            print(f"[{label}] {len(rec)} messages")
            return
        gaps = np.diff(rec[:, 0]) * 1e3
        stamp_gaps = np.diff(rec[:, 2]) * 1e3
        missed = int(np.sum(np.diff(rec[:, 1]) - 1))
        print(f"[{label}] msgs={len(rec)} rate={len(rec)/(t1-t0):.0f}Hz seq_missed={missed}")
        print(f"[{label}] arrival gap_ms:      mean={gaps.mean():.3f} p99={np.percentile(gaps, 99):.2f} max={gaps.max():.2f}")
        print(f"[{label}] server-stamp gap_ms: mean={stamp_gaps.mean():.3f} p99={np.percentile(stamp_gaps, 99):.2f} max={stamp_gaps.max():.2f}")

    def stop(self):
        self._run = False
        self._thread.join()


def check_services(client: XbotZmqClient, service_url: str, check: Checker):
    names = client.get_joint_names()
    check(len(names) > 0, f"joint_names ({len(names)})")
    urdf = client.get_urdf()
    check(len(urdf) > 1000, f"urdf ({len(urdf)} chars)")
    imus = client._get_imu_names_remote()
    check(isinstance(imus, list), f"imu_names {imus}")

    st = client.get_status()
    print("status:", st)
    check(st["zmq_io_state_ok"] and st["zmq_io_state"] == "Running", "status: zmq_io Running")
    check(0 <= st["state_last_publish_age_s"] < 0.05, "status: state age fresh")

    check(client.get_plugin_status("zmq_io") == "Running", "plugin_status zmq_io")
    r, dt = raw_request(service_url, yaml.dump({"type": "plugin_status", "plugin": "no_such_plugin"}))
    check(r != "TIMEOUT" and r["success"] is False, f"plugin_status unknown plugin -> {r} ({dt*1e3:.0f} ms)")

    for payload, what in [("{type: [unclosed", "malformed yaml"),
                          ("- just\n- a list\n", "non-map yaml"),
                          (yaml.dump({"foo": 1}), "missing type"),
                          (yaml.dump({"type": "nope"}), "unknown type"),
                          (yaml.dump({"type": "set_filter_frequency_hz", "enabled": True}), "missing cutoff_hz"),
                          (yaml.dump({"type": "set_filter_frequency_hz", "enabled": "maybe", "cutoff_hz": 3}), "bad bool"),
                          (yaml.dump({"type": "plugin_command", "plugin": "zmq_io", "command": "stop"}), "plugin_command refused"),
                          (yaml.dump({"type": "safety_restore"}), "safety_restore refused"),
                          (yaml.dump({"type": "traj_submit", "joint_names": ["x"], "ctrl_mode": [63], "n_waypoints": 1}), "traj_submit without waypoints"),
                          (yaml.dump({"type": "traj_fetch"}), "traj_fetch without id"),
                          (yaml.dump({"type": "traj_status", "id": 999999}), "traj_status unknown id")]:
        r, _ = raw_request(service_url, payload)
        check(r != "TIMEOUT" and r.get("success") is False, f"{what} -> {r}")
    check(client.get_plugin_status("zmq_io") == "Running", "service alive after bad requests")

    st0 = client.get_status()
    t0 = time.monotonic()
    client.set_filter_frequency_hz(7.5, enabled=True)
    print(f"set_filter_frequency_hz took {1e3*(time.monotonic()-t0):.1f} ms")
    st1 = client.get_status()
    check(st1["filter_enabled"] and abs(st1["filter_cutoff_hz"] - 7.5) < 1e-9,
          f"filter set: enabled={st1['filter_enabled']} cutoff={st1['filter_cutoff_hz']}")
    client.set_filter_frequency_hz(st0["filter_cutoff_hz"], enabled=st0["filter_enabled"])
    st2 = client.get_status()
    check(st2["filter_enabled"] == st0["filter_enabled"] and st2["filter_cutoff_hz"] == st0["filter_cutoff_hz"],
          "filter restored")


def measure_stream(client: XbotZmqClient, service_url: str, state_url: str):
    st0 = client.get_status()
    # Re-sends the current filter settings, so the requests change nothing.
    filter_req = yaml.dump({"type": "set_filter_frequency_hz",
                            "enabled": st0["filter_enabled"], "cutoff_hz": st0["filter_cutoff_hz"]})
    mon = StreamMonitor(state_url)
    try:
        time.sleep(1.0)
        t0 = time.monotonic()
        time.sleep(3.0)
        mon.report(t0, time.monotonic(), "idle")

        t0 = time.monotonic()
        n = 0
        rounds = []
        while time.monotonic() - t0 < 3.0:
            a = time.monotonic()
            raw_request(service_url, yaml.dump({"type": "urdf"}))
            raw_request(service_url, yaml.dump({"type": "status"}))
            raw_request(service_url, filter_req)
            rounds.append(time.monotonic() - a)
            n += 3
        mon.report(t0, time.monotonic(), f"during {n} requests")
        print(f"urdf+status+filter round trip: mean {1e3*np.mean(rounds):.1f} ms, max {1e3*np.max(rounds):.1f} ms")
    finally:
        mon.stop()


def check_commands(client: XbotZmqClient, check: Checker):
    names = list(client.get_joint_names())
    n = len(names)
    client.sense()
    # the reported reference, not the measured position: under load they differ, and holding
    # the measured position would move the robot
    q0 = client.get_joints_state().pos_ref.copy()
    cmd = JointsCommand(joint_names=names,
                        pvesd=np.column_stack([q0, np.zeros(n), np.zeros(n), np.full(n, 500.0), np.full(n, 10.0)]),
                        ctrl_mode=np.full((n, 1), 63, dtype=np.int32))
    t0 = time.monotonic()
    while time.monotonic() - t0 < 2.0:
        client.send_command(cmd)
        time.sleep(0.01)
    client.sense()
    js = client.get_joints_state()
    check(np.allclose(js.pos_ref, q0, atol=1e-6) and np.allclose(js.stiff, 500.0),
          "commands applied (pos_ref, stiffness)")


class TrajFactory:
    """Trajectories on all joints, around the position reference at creation.

    The trajectories start from the position reference (pos_ref in the state stream), which
    is what the server's start check uses while zmq_io commands the joints. The checks run
    back to back, so zmq_io keeps commanding the joints from check_commands() on (the 1 s
    command timeout never expires); with the safety filter disabled pos_ref equals the
    reference zmq_io sets.
    """

    def __init__(self, client: XbotZmqClient):
        self.client = client
        self.names = list(client.get_joint_names())
        self.refresh()

    def refresh(self):
        # pos_ref is the HAL feedback of the reference: in the sim it reaches a new reference
        # (e.g. the hold after a cancel) in ~50 ms, then stays within ~3e-4 rad of it
        time.sleep(0.1)
        self.client.sense()
        self.q0 = self.client.get_joints_state().pos_ref.copy()

    def make(self, duration, amp=0.0, offset=0.0, ramp=0.0, freq=0.5, dt=0.01, q_start=None):
        """Waypoints every dt: q_start + offset + ramp*t/duration + amp*sin(2 pi freq t).
        Returns (times, pvesd)."""
        q_start = self.q0 if q_start is None else q_start
        times = np.arange(0.0, duration + 1e-9, dt)
        shape = amp * np.sin(2 * np.pi * freq * times) + ramp * times / max(duration, 1e-9)
        pos = q_start[None, :] + offset + shape[:, None]
        pvesd = np.zeros((len(times), len(self.names), 5))
        pvesd[:, :, 0] = pos
        pvesd[:, :, 3] = 500.0
        pvesd[:, :, 4] = 10.0
        return times, pvesd

    def submit(self, times, pvesd, **kw):
        return self.client.submit_trajectory(times, pvesd, self.names, 63, **kw)

    def execute(self, times, pvesd, **kw):
        return self.client.execute_trajectory(times, pvesd, self.names, 63, timeout_s=60.0, **kw)

    def go_to(self, target, duration=1.0):
        """Linear trajectory from the current reference to target."""
        self.refresh()
        times = np.array([0.0, duration])
        pvesd = np.zeros((2, len(self.names), 5))
        pvesd[0, :, 0], pvesd[1, :, 0] = self.q0, target
        pvesd[:, :, 3], pvesd[:, :, 4] = 500.0, 10.0
        return self.execute(times, pvesd, interp="linear")


def wait_ended(client, traj_id, timeout_s=30.0):
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout_s:
        st = client.get_trajectory_status(traj_id)
        if st["state"] not in ("queued", "running"):
            return st
        time.sleep(0.02)
    raise TimeoutError(f"trajectory {traj_id} did not end")


def check_trajectories(client: XbotZmqClient, state_url: str, check: Checker):
    f = TrajFactory(client)
    period = 0.001
    # the checks move around this reference and come back to it; holds (cancel) keep the
    # reference, so the posture must not drift across the checks
    home = f.q0.copy()
    client.sense()
    q_meas_start = client.get_joints_state().pos_joint.copy()

    # --- execution without recording ---
    times, pvesd = f.make(1.0, amp=0.03)
    rec = f.execute(times, pvesd)
    check(rec.state == "success" and rec.data is None and abs(rec.ticks - 1000) <= 5,
          f"execute without recording: {rec}")

    # --- recording of all groups, linear and zoh ---
    for interp in ("linear", "zoh"):
        f.refresh()
        times, pvesd = f.make(1.0, amp=0.03, dt=0.05)
        rec = f.execute(times, pvesd, interp=interp, record=TRAJ_RECORD_GROUPS)
        check(rec.state == "success" and rec.data is not None and len(rec.time) == rec.ticks and not rec.truncated,
              f"[{interp}] recorded {len(rec.time)} samples, {rec.ticks} ticks, {rec.overruns} overruns")
        check(rec.columns_per_joint[:3] == ["joint/pos", "joint/vel", "joint/eff"] and len(rec.columns_per_joint) == 18,
              f"[{interp}] columns_per_joint: {rec.columns_per_joint}")
        if interp == "linear":
            expected = np.stack([np.interp(rec.time, times, pvesd[:, j, 0]) for j in range(len(f.names))], axis=1)
        else:
            idx = np.searchsorted(times, rec.time, side="right") - 1
            expected = pvesd[idx, :, 0]
        err = np.abs(rec.get("commanded/pos") - expected).max()
        check(err < 1e-9, f"[{interp}] commanded/pos matches the waypoints (max err {err:.2e})")
        check(np.allclose(rec.get("commanded/stiffness"), 500.0) and np.allclose(rec.get("filtered_references/stiffness")[5:], 500.0),
              f"[{interp}] commanded and filtered stiffness 500")
        # the applied reference follows a commanded one from 0-10 ticks before (ticks and sim
        # steps are not in lockstep); in the sim it differs from it by up to ~3e-4 rad
        fr, cp = rec.get("filtered_references/pos"), rec.get("commanded/pos")
        applied = np.min([np.abs(fr[10:] - cp[10 - lag:len(cp) - lag]) for lag in range(11)], axis=0).max()
        check(applied < 1e-3, f"[{interp}] filtered_references/pos follows commanded/pos (max diff {applied:.2e})")
        track = np.abs(rec.get("joint/pos") - rec.get("commanded/pos")).max()
        print(f"[{interp}] max |joint/pos - commanded/pos| {track:.4f} rad (tracking under load)")
        check(abs(np.diff(rec.time).mean() - period) < 1e-4, f"[{interp}] tick period {np.diff(rec.time).mean()*1e3:.3f} ms")
    mdiff = np.abs(rec.get("motor/pos") - rec.get("joint/pos")).max()
    vdiff = np.abs(rec.get("motor/vel") - rec.get("joint/vel")).max()
    tau = rec.get("motor/torque")
    temp = rec.get("temperature/motor")
    print(f"motor vs joint: max |pos diff| {mdiff:.3e} rad, max |vel diff| {vdiff:.3e} rad/s; "
          f"motor/torque {'NaN' if np.isnan(tau).all() else f'range {np.nanmin(tau):.2f}..{np.nanmax(tau):.2f}'}; "
          f"temperature/motor range {temp.min():.1f}..{temp.max():.1f}")

    # --- status, fetch while running, reject, cancel ---
    f.refresh()
    times, pvesd = f.make(2.0)
    a = f.submit(times, pvesd)
    time.sleep(0.3)
    st = client.get_trajectory_status(a)
    check(st["state"] == "running" and 0.1 < st["elapsed"] < 1.0, f"status running: {st}")
    allst = client.get_trajectory_status()
    check(allst["running"] is not None and allst["running"]["id"] == a, f"status overview: {allst}")
    check.raises(lambda: client.fetch_trajectory_result(a), "still running", "fetch while running")
    check.raises(lambda: f.submit(times, pvesd), "running or queued", "policy reject while running")
    check(client.cancel_trajectory(a) == 1, "cancel running")
    rec = client.fetch_trajectory_result(a)
    check(rec.state == "cancelled" and rec.reason == "cancelled by request", f"cancelled result: {rec}")
    check.raises(lambda: client.fetch_trajectory_result(a), "unknown trajectory id", "fetch twice")
    check.raises(lambda: client.cancel_trajectory(a), "no running or queued", "cancel ended")

    # --- queue: order, continuity, queue full, cancel all ---
    f.refresh()
    ta, pa = f.make(1.0, amp=0.03)
    tb, pb = f.make(0.5, q_start=pa[-1, :, 0])
    a = f.submit(ta, pa, record=["joint"])
    b = f.submit(tb, pb, policy="queue", record=["joint"])
    st = client.get_trajectory_status(b)
    check(st["state"] == "queued" and st["queue_position"] == 0, f"queued: {st}")
    wait_ended(client, b)
    ra, rb = client.fetch_trajectory_result(a), client.fetch_trajectory_result(b)
    gap = rb.start_time - (ra.start_time + ra.elapsed)
    check(ra.state == rb.state == "success" and 0 <= gap < 0.01,
          f"queue order: b starts {gap*1e3:.1f} ms after a ends")

    f.refresh()
    ta, pa = f.make(3.0)
    a = f.submit(ta, pa)
    tc, pc = f.make(0.5, offset=0.2)
    check.raises(lambda: f.submit(tc, pc, policy="queue"), "last waypoint of trajectory", "queue continuity")
    queued = [f.submit(*f.make(0.2), policy="queue") for _ in range(8)]
    check.raises(lambda: f.submit(*f.make(0.2), policy="queue"), "queue is full", "queue full (8)")
    check(client.cancel_trajectory("all") == 9, "cancel all (1 running + 8 queued)")
    check(all(client.get_trajectory_status(i)["state"] == "cancelled" for i in [a] + queued), "all cancelled")
    for i in [a] + queued:
        client.fetch_trajectory_result(i)

    # --- preempt ---
    f.refresh()
    ta, pa = f.make(3.0)
    a = f.submit(ta, pa, record=["joint"])
    time.sleep(0.5)
    b = f.submit(*f.make(1.0, amp=0.03), policy="preempt")
    wait_ended(client, b)
    ra, rb = client.fetch_trajectory_result(a), client.fetch_trajectory_result(b)
    check(ra.state == "preempted" and ra.reason == f"preempted by trajectory {b}" and 300 < len(ra.time) < 1500,
          f"preempted: {ra}")
    check(rb.state == "success", f"preempting one: {rb}")

    # --- start tolerance ---
    f.refresh()
    check.raises(lambda: f.submit(*f.make(0.5, offset=0.08)), "more than the start tolerance", "start tolerance at submit")
    c = f.submit(*f.make(0.5, offset=0.08), start_tolerance=0.1)
    st = wait_ended(client, c)
    check(st["state"] == "success", f"start_tolerance 0.1 accepts 0.08 rad: {st}")
    client.fetch_trajectory_result(c)
    f.go_to(home)
    # b continues a, but a is cancelled early: the reference is then the hold position, away
    # from a's last waypoint, and b is rejected when it would start
    f.refresh()
    ta, pa = f.make(2.0, ramp=0.06)
    a = f.submit(ta, pa)
    b = f.submit(*f.make(0.3, q_start=pa[-1, :, 0]), policy="queue", start_tolerance=0.02)
    time.sleep(0.3)
    client.cancel_trajectory(a)
    st = wait_ended(client, b)
    check(st["state"] == "rejected" and "from its position reference" in st["reason"], f"start tolerance at start: {st}")
    client.fetch_trajectory_result(a)
    client.fetch_trajectory_result(b)

    # --- streamed commands ignored meanwhile ---
    f.refresh()
    ta, pa = f.make(1.5, amp=0.03)
    a = f.submit(ta, pa, record=["commanded", "filtered_references"])
    n = len(f.names)
    stream = JointsCommand(joint_names=f.names,
                           pvesd=np.column_stack([f.q0 + 0.1, np.zeros(n), np.zeros(n), np.full(n, 500.0), np.full(n, 10.0)]),
                           ctrl_mode=np.full((n, 1), 63, dtype=np.int32))
    t0 = time.monotonic()
    while time.monotonic() - t0 < 1.0:
        client.send_command(stream)
        time.sleep(0.01)
    wait_ended(client, a)
    rec = client.fetch_trajectory_result(a)
    dev = np.abs(rec.get("filtered_references/pos") - rec.get("commanded/pos")).max()
    check(rec.state == "success" and dev < 0.02, f"streamed commands ignored: max |filtered - commanded| {dev:.4f} rad")
    # hold where the trajectory ended, so the stream above is not what the robot keeps
    f.refresh()
    f.execute(*f.make(0.2))

    # --- recording budget ---
    f.refresh()
    long_t, long_p = f.make(50.0, dt=0.1)  # ~84 MiB recording of all groups: 3 fit in 256 MiB
    ids = []
    try:
        ids.append(f.submit(long_t, long_p, record=TRAJ_RECORD_GROUPS))
        ids.append(f.submit(long_t, long_p, record=TRAJ_RECORD_GROUPS, policy="queue"))
        ids.append(f.submit(long_t, long_p, record=TRAJ_RECORD_GROUPS, policy="queue"))
        check.raises(lambda: ids.append(f.submit(long_t, long_p, record=TRAJ_RECORD_GROUPS, policy="queue")),
                     "used by queued or running", "recording budget")
        mb = client.get_trajectory_status()["recording_mb_in_use"]
        check(200 < mb < 256, f"recording_mb_in_use {mb:.1f}")
    finally:
        client.cancel_trajectory("all")
        for i in ids:
            client.fetch_trajectory_result(i)
    mb = client.get_trajectory_status()["recording_mb_in_use"]
    check(mb < 0.01, f"recording_mb_in_use after fetching: {mb:.3f}")

    # --- state stream during a recorded trajectory ---
    f.refresh()
    mon = StreamMonitor(state_url)
    try:
        time.sleep(0.5)
        t0 = time.monotonic()
        rec = f.execute(*f.make(3.0, amp=0.03), record=TRAJ_RECORD_GROUPS)
        mon.report(t0, time.monotonic(), "during a recorded trajectory")
        check(rec.state == "success", f"recorded 3 s trajectory: {rec}")
    finally:
        mon.stop()

    # --- no posture drift ---
    f.go_to(home)
    time.sleep(0.5)
    client.sense()
    js = client.get_joints_state()
    ref_drift = np.abs(js.pos_ref - home).max()
    meas_drift = np.abs(js.pos_joint - q_meas_start).max()
    check(ref_drift < 1e-3 and meas_drift < 0.03,
          f"posture back at the start: max |ref - start ref| {ref_drift:.4f}, max |measured - start measured| {meas_drift:.4f} rad")


def main():
    args = parse_args()
    service_url = f"tcp://{args.remote_ip}:{args.tcp_service_port}"
    state_url = f"tcp://{args.remote_ip}:{args.tcp_pub_port}"
    client = XbotZmqClient(protocol="tcp", remote_ip=args.remote_ip,
                           tcp_service_port=args.tcp_service_port,
                           tcp_pub_port=args.tcp_pub_port,
                           tcp_cmd_port=args.tcp_cmd_port,
                           verbose=False).start()
    check = Checker()
    if not args.stream_only:
        check_services(client, service_url, check)
    measure_stream(client, service_url, state_url)
    if not args.stream_only and not args.no_commands:
        check_commands(client, check)
        if not args.no_trajectories:
            check_trajectories(client, state_url, check)
    if not args.stream_only:
        print("ALL PASS" if check.ok else "SOME FAILED")
    return 0 if check.ok else 1


if __name__ == "__main__":
    sys.exit(main())
