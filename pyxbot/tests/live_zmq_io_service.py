"""Manual check of a running zmq_io plugin: request/reply service and state stream.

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
  (stiffness 500, damping 10, control mode 63) and checks they are applied.

--stream-only runs only the stream measurement; it sends no malformed requests, so it
can also be run against older zmq_io versions for comparison.
"""
import argparse
import sys
import threading
import time

import numpy as np
import yaml
import zmq

from pyxbot.zmq_client import XbotZmqClient, JointsCommand


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--remote_ip", type=str, default="localhost")
    parser.add_argument("--tcp_service_port", type=int, default=5557)
    parser.add_argument("--tcp_pub_port", type=int, default=5559)
    parser.add_argument("--tcp_cmd_port", type=int, default=5558)
    parser.add_argument("--stream-only", action="store_true",
                        help="Only measure the state stream while requests are served.")
    parser.add_argument("--no-commands", action="store_true",
                        help="Do not send joint commands.")
    return parser.parse_args()


class Checker:
    def __init__(self):
        self.ok = True

    def __call__(self, cond, what):
        print(("PASS " if cond else "FAIL ") + what)
        self.ok &= bool(cond)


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
                          (yaml.dump({"type": "safety_restore"}), "safety_restore refused")]:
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
    q0 = client.get_joints_state().pos_joint.copy()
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
    if not args.stream_only:
        print("ALL PASS" if check.ok else "SOME FAILED")
    return 0 if check.ok else 1


if __name__ == "__main__":
    sys.exit(main())
