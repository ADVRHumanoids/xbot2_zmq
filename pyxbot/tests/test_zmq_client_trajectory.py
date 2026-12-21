import threading
import unittest

import numpy as np
import yaml
import zmq

from pyxbot.zmq_client import XbotZmqClient, TrajectoryRecord


class FakeMultipartServer:
    """REP server answering each request with the next (yaml reply, [binary frames])."""

    def __init__(self, replies):
        self._ctx = zmq.Context.instance()
        self._socket = self._ctx.socket(zmq.REP)
        self._socket.setsockopt(zmq.LINGER, 0)
        self._port = self._socket.bind_to_random_port("tcp://127.0.0.1")
        self._replies = list(replies)
        self.requests = []  # (yaml dict, [binary frames])
        self._thread = threading.Thread(target=self._run, daemon=True)

    @property
    def port(self):
        return self._port

    def start(self):
        self._thread.start()
        return self

    def join(self):
        self._thread.join(timeout=2.0)
        self._socket.close()

    def _run(self):
        for reply, blobs in self._replies:
            frames = self._socket.recv_multipart()
            self.requests.append((yaml.safe_load(frames[0]), frames[1:]))
            self._socket.send_multipart([yaml.safe_dump(reply).encode()] + list(blobs))


def record_reply(traj_id, joint_names, columns, data):
    """traj_fetch reply for a (T, N, C) recording."""
    n_samples = data.shape[0]
    time = np.arange(n_samples) * 0.001
    blob = np.column_stack([time, data.reshape(n_samples, -1)]).astype(np.float64).tobytes()
    header = {"success": True, "data": {
        "id": traj_id, "state": "success", "reason": "", "ticks": n_samples, "overruns": 0,
        "truncated": False, "start_time": 12.5, "elapsed": float(time[-1]), "duration": float(time[-1]),
        "joint_names": joint_names, "record": sorted({c.split("/")[0] for c in columns}),
        "columns_per_joint": columns, "n_samples": n_samples}}
    return header, [blob]


class TestXbotZmqClientTrajectory(unittest.TestCase):

    def _client(self, server):
        return XbotZmqClient(protocol="tcp", remote_ip="127.0.0.1",
                             tcp_service_port=server.port, verbose=False)

    def test_submit_sends_header_and_waypoints(self):
        server = FakeMultipartServer([({"success": True, "data": {"id": 7}}, [])]).start()
        client = self._client(server)
        times = np.array([0.0, 0.5, 1.0])
        pvesd = np.arange(3 * 2 * 5, dtype=np.float64).reshape(3, 2, 5)

        traj_id = client.submit_trajectory(times, pvesd, ["j1", "j2"], ctrl_mode=[63, 1],
                                           interp="linear", record=["joint", "commanded"],
                                           policy="queue", start_tolerance=0.1)
        server.join()

        self.assertEqual(traj_id, 7)
        header, blobs = server.requests[0]
        self.assertEqual(header, {"type": "traj_submit", "joint_names": ["j1", "j2"], "ctrl_mode": [63, 1],
                                  "n_waypoints": 3, "interp": "linear", "record": ["joint", "commanded"],
                                  "policy": "queue", "start_tolerance": 0.1})
        self.assertEqual(len(blobs), 1)
        wp = np.frombuffer(blobs[0], dtype=np.float64).reshape(3, 11)
        np.testing.assert_array_equal(wp[:, 0], times)
        np.testing.assert_array_equal(wp[:, 1:], pvesd.reshape(3, 10))

    def test_submit_scalar_ctrl_mode_and_defaults(self):
        server = FakeMultipartServer([({"success": True, "data": {"id": 1}}, [])]).start()
        client = self._client(server)
        client.submit_trajectory([0.0], np.zeros((1, 2, 5)), ["a", "b"], ctrl_mode=63)
        server.join()
        header, _ = server.requests[0]
        self.assertEqual(header["ctrl_mode"], [63, 63])
        self.assertEqual(header["interp"], "zoh")
        self.assertEqual(header["policy"], "reject")
        self.assertEqual(header["record"], [])
        self.assertNotIn("start_tolerance", header)

    def test_submit_validates_shapes_locally(self):
        client = XbotZmqClient(protocol="tcp", verbose=False)
        with self.assertRaises(ValueError):
            client.submit_trajectory([0.0, 1.0], np.zeros((2, 3, 5)), ["a", "b"], ctrl_mode=63)
        with self.assertRaises(ValueError):
            client.submit_trajectory([0.0], np.zeros((1, 1, 5)), ["a"], ctrl_mode=[63, 63])
        with self.assertRaises(ValueError):
            client.submit_trajectory([0.0], np.zeros((1, 1, 5)), ["a"], ctrl_mode=63, record=["nope"])

    def test_refused_submit_raises(self):
        server = FakeMultipartServer([({"success": False, "message": "trajectory refused: busy"}, [])]).start()
        client = self._client(server)
        with self.assertRaisesRegex(RuntimeError, "busy"):
            client.submit_trajectory([0.0], np.zeros((1, 1, 5)), ["a"], ctrl_mode=63)
        server.join()

    def test_fetch_parses_recording(self):
        joints = ["j1", "j2"]
        columns = ["joint/pos", "joint/vel", "commanded/pos"]
        data = np.random.default_rng(0).normal(size=(4, 2, 3))
        server = FakeMultipartServer([record_reply(3, joints, columns, data)]).start()
        client = self._client(server)

        rec = client.fetch_trajectory_result(3)
        server.join()

        self.assertEqual(server.requests[0][0], {"type": "traj_fetch", "id": 3})
        self.assertIsInstance(rec, TrajectoryRecord)
        self.assertEqual(rec.state, "success")
        self.assertEqual(rec.start_time, 12.5)
        np.testing.assert_allclose(rec.time, np.arange(4) * 0.001)
        np.testing.assert_array_equal(rec.data, data)
        np.testing.assert_array_equal(rec.get("commanded/pos"), data[:, :, 2])
        np.testing.assert_array_equal(rec.get("joint/vel", "j2"), data[:, 1, 1])
        with self.assertRaises(KeyError):
            rec.get("motor/pos")

    def test_fetch_without_recording(self):
        header = {"success": True, "data": {"id": 2, "state": "cancelled", "reason": "cancelled by request",
                                            "ticks": 10, "joint_names": ["a"], "record": [],
                                            "columns_per_joint": [], "n_samples": 0}}
        server = FakeMultipartServer([(header, [])]).start()
        rec = self._client(server).fetch_trajectory_result(2)
        server.join()
        self.assertEqual(rec.state, "cancelled")
        self.assertIsNone(rec.data)
        self.assertEqual(len(rec.time), 0)

    def test_execute_polls_status_then_fetches(self):
        data = np.zeros((2, 1, 1))
        server = FakeMultipartServer([
            ({"success": True, "data": {"id": 9}}, []),
            ({"success": True, "data": {"id": 9, "state": "queued", "queue_position": 0}}, []),
            ({"success": True, "data": {"id": 9, "state": "running", "elapsed": 0.1}}, []),
            ({"success": True, "data": {"id": 9, "state": "success"}}, []),
            record_reply(9, ["a"], ["joint/pos"], data),
        ]).start()
        client = self._client(server)

        rec = client.execute_trajectory([0.0, 0.001], np.zeros((2, 1, 5)), ["a"], ctrl_mode=63,
                                        record=["joint"], poll_period_s=0.0)
        server.join()

        self.assertEqual(rec.id, 9)
        types = [r[0]["type"] for r in server.requests]
        self.assertEqual(types, ["traj_submit", "traj_status", "traj_status", "traj_status", "traj_fetch"])
        self.assertEqual(server.requests[1][0], {"type": "traj_status", "id": 9})

    def test_execute_without_wait_returns_id(self):
        server = FakeMultipartServer([({"success": True, "data": {"id": 4}}, [])]).start()
        traj_id = self._client(server).execute_trajectory([0.0], np.zeros((1, 1, 5)), ["a"], 63, wait=False)
        server.join()
        self.assertEqual(traj_id, 4)

    def test_execute_timeout_does_not_cancel(self):
        server = FakeMultipartServer([
            ({"success": True, "data": {"id": 5}}, []),
            ({"success": True, "data": {"id": 5, "state": "running"}}, []),
        ]).start()
        client = self._client(server)
        with self.assertRaises(TimeoutError):
            client.execute_trajectory([0.0], np.zeros((1, 1, 5)), ["a"], 63, timeout_s=0.0, poll_period_s=0.0)
        server.join()
        self.assertEqual([r[0]["type"] for r in server.requests], ["traj_submit", "traj_status"])

    def test_cancel(self):
        server = FakeMultipartServer([
            ({"success": True, "data": {"cancelled": 2}}, []),
            ({"success": True, "data": {"cancelled": 1}}, []),
        ]).start()
        client = self._client(server)
        self.assertEqual(client.cancel_trajectory(), 2)
        self.assertEqual(client.cancel_trajectory(6), 1)
        server.join()
        self.assertEqual(server.requests[0][0], {"type": "traj_cancel", "id": "all"})
        self.assertEqual(server.requests[1][0], {"type": "traj_cancel", "id": 6})

    def test_status_without_id(self):
        server = FakeMultipartServer([
            ({"success": True, "data": {"running": None, "queue": [], "ended": [1], "recording_mb_in_use": 0.5}}, []),
        ]).start()
        status = self._client(server).get_trajectory_status()
        server.join()
        self.assertEqual(server.requests[0][0], {"type": "traj_status"})
        self.assertIsNone(status["running"])
        self.assertEqual(status["ended"], [1])


if __name__ == "__main__":
    unittest.main()
