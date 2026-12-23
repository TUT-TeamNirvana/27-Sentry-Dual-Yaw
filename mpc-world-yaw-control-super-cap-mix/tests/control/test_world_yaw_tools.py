"""Tests for actual least-squares identification and the CSV socket recorder."""
import csv
import importlib.util
import socket
import tempfile
import threading
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]


def module(name):
    spec = importlib.util.spec_from_file_location(name, ROOT / "tools" / f"{name}.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


class ToolsTests(unittest.TestCase):
    def test_fit_and_reject_bad_model(self):
        fit = module("fit_world_yaw")
        t = np.linspace(0, 20, 2000)
        rate = np.sin(t) + 0.3 * np.sin(2.3 * t)
        accel = np.cos(t) + 0.69 * np.cos(2.3 * t)
        # QDU mid-flight terms: voltage ≈ j_yaw * accel + yaw_k * rate
        x = np.column_stack((accel, rate))
        actual = np.array([50.0, 12.0])
        inferred = fit.identify(x, x @ actual)
        np.testing.assert_allclose(inferred, actual)
        fit.validate(inferred, x, x @ actual)
        with self.assertRaises(ValueError):
            fit.identify(np.ones((200, 2)), np.ones(200))
        with self.assertRaises(ValueError):
            fit.validate(inferred, x, -x @ actual)

    def test_socket_fragmentation(self):
        recorder = module("world_yaw_rtt")
        with socket.socket() as listener:
            listener.bind(("127.0.0.1", 0))
            listener.listen(1)
            def send():
                with listener.accept()[0] as connection:
                    row = ("WY," + ",".join("1" for _ in recorder.COLUMNS[1:]) + "\n").encode()
                    connection.sendall(row[:7])
                    connection.sendall(row[7:] + row)
            worker = threading.Thread(target=send)
            worker.start()
            with tempfile.TemporaryDirectory(dir=ROOT / "build") as directory:
                output = Path(directory) / "trace.csv"
                recorder.record("127.0.0.1", listener.getsockname()[1], 2, output)
                with output.open(newline="") as file:
                    rows = list(csv.reader(file))
                self.assertEqual(len(rows), 3)
                self.assertEqual(rows[0], recorder.COLUMNS)
            worker.join(timeout=2)
            self.assertFalse(worker.is_alive())


if __name__ == "__main__":
    unittest.main()
