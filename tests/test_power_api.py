from __future__ import annotations

import json
import math
import sys
import subprocess
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "python"))

import panel_worker


def read(rel: str) -> str:
    return (ROOT / rel).read_text(encoding="utf-8", errors="ignore")


class FakeRail:
    def __init__(self, watts):
        self.watts = watts
        self.calls = 0

    def get_power(self):
        self.calls += 1
        return self.watts


class FakePowerCornea:
    def __init__(self, vsys=0.5123, vddio=0.0587):
        self.pwr = {
            "vsys": FakeRail(vsys),
            "vddio": FakeRail(vddio),
        }


class PowerWorkerTests(unittest.TestCase):
    def test_worker_protocol_emits_error_for_unavailable_power(self):
        request = (
            json.dumps({"id": 1, "cmd": "getPower", "args": {}})
            + "\n"
            + json.dumps({"id": 2, "cmd": "shutdown", "args": {}})
            + "\n"
        ).encode()
        process = subprocess.run(
            [sys.executable, str(ROOT / "python" / "panel_worker.py")],
            input=request,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            check=False,
            timeout=5,
        )
        responses = [
            json.loads(line)
            for line in process.stdout.decode().splitlines()
            if line.strip()
        ]
        self.assertEqual(0, process.returncode)
        self.assertFalse(responses[0]["success"])
        self.assertIn("not initialized", responses[0]["error"])

    def test_worker_reads_both_named_rails_and_converts_watts_to_mw(self):
        worker = panel_worker.Worker()
        worker.cornea = FakePowerCornea()

        result = worker.cmd_getPower({})

        self.assertAlmostEqual(512.3, result["vsys_power_mw"])
        self.assertAlmostEqual(58.7, result["vddio_power_mw"])
        self.assertEqual(1, worker.cornea.pwr["vsys"].calls)
        self.assertEqual(1, worker.cornea.pwr["vddio"].calls)

    def test_get_power_uses_one_persistent_worker_rpc_without_spawn_or_init(self):
        bridge = read("src/pythonbridge.cpp")
        bridge_header = read("src/pythonbridge.h")
        subprocess_source = read("src/panelsubprocess.cpp")
        start = bridge.index("QVariantMap PythonBridge::getPowerMeasurements")
        body = bridge[start:bridge.index("QVariantMap PythonBridge::getPackageVersions", start)]
        send_start = subprocess_source.index("QJsonObject PanelSubprocess::sendBlocking(")
        send_body = subprocess_source[
            send_start:subprocess_source.index(
                "QJsonObject PanelSubprocess::sendBlockingImpl", send_start
            )
        ]

        self.assertIn("bool m_useSubprocess = true;", bridge_header)
        self.assertIn('subprocessCall(instanceId, "getPower", {}, 10000)', body)
        self.assertNotIn("spawn(", body)
        self.assertNotIn("createDeviceInstance", body)
        self.assertNotIn("spawn(", send_body)
        self.assertNotIn("start(", send_body)

    def test_worker_batches_both_rails_in_one_serial_rpc_handler(self):
        worker = read("python/panel_worker.py")
        start = worker.index("    def cmd_getPower")
        body = worker[start:worker.index("    def cmd_sendImage", start)]

        self.assertIn('for rail_name in ("vsys", "vddio")', body)
        self.assertEqual(1, body.count("power[rail_name].get_power()"))

    def test_worker_rejects_non_finite_power(self):
        for invalid in (math.nan, math.inf, -math.inf):
            with self.subTest(value=invalid):
                worker = panel_worker.Worker()
                worker.cornea = FakePowerCornea(vsys=invalid)

                with self.assertRaisesRegex(RuntimeError, "non-finite vsys"):
                    worker.cmd_getPower({})

    def test_worker_rejects_mw_conversion_overflow(self):
        worker = panel_worker.Worker()
        worker.cornea = FakePowerCornea(vsys=sys.float_info.max)

        with self.assertRaisesRegex(RuntimeError, "after mW conversion"):
            worker.cmd_getPower({})

    def test_worker_rejects_mw_sentinel(self):
        worker = panel_worker.Worker()
        worker.cornea = FakePowerCornea(vsys=-0.999)

        with self.assertRaisesRegex(RuntimeError, "sentinel vsys"):
            worker.cmd_getPower({})

    def test_worker_requires_both_rails(self):
        worker = panel_worker.Worker()
        worker.cornea = FakePowerCornea()
        del worker.cornea.pwr["vddio"]

        with self.assertRaisesRegex(RuntimeError, "vddio"):
            worker.cmd_getPower({})


class PowerSourceContractTests(unittest.TestCase):
    def test_embedded_and_subprocess_paths_use_same_power_contract(self):
        bridge = read("src/pythonbridge.cpp")
        worker = read("python/panel_worker.py")

        self.assertIn('subprocessCall(instanceId, "getPower"', bridge)
        self.assertIn('PyObject_GetAttrString(instance, "pwr")', bridge)
        self.assertIn('PyObject_GetItem(pwr, key)', bridge)
        self.assertIn('PyObject_CallMethod(rail, "get_power", nullptr)', bridge)
        self.assertIn('result["power_error"] = reason', bridge)
        self.assertIn('"getPower":             worker.cmd_getPower', worker)
        self.assertIn('power[rail_name].get_power()', worker)

    def test_tcp_get_power_requires_serial_and_returns_named_mw_fields(self):
        tcp = read("src/tcpserver.cpp")

        start = tcp.index("QJsonObject TcpServer::handleGetPower")
        body = tcp[start:tcp.index("QJsonObject TcpServer::handleGetStatus", start)]
        self.assertIn("Missing 'serial' parameter", body)
        self.assertIn("getPowerBySerial(serial)", body)
        self.assertIn('data["vsys_power_mw"]', body)
        self.assertIn('data["vddio_power_mw"]', body)

    def test_worker_failure_is_preserved_as_tcp_failure(self):
        bridge = read("src/pythonbridge.cpp")
        tcp = read("src/tcpserver.cpp")

        # A failed worker reply must not be converted into a map containing
        # default -999 values and then reported as success by TCP.
        self.assertIn('reply.value("success").toBool(false)', bridge)
        self.assertIn('result["power_error"] = reason', bridge)
        self.assertIn("POWER_READ_FAILED", tcp)
        self.assertIn('obj["errorCode"] = QStringLiteral("POWER_READ_FAILED")', tcp)
        self.assertIn("!std::isfinite(vsys)", tcp)
        self.assertIn("vsys == -999.0", tcp)
        self.assertIn("!std::isfinite(vddio)", tcp)
        self.assertIn("vddio == -999.0", tcp)

    def test_application_version_is_1132(self):
        self.assertIn('app.setApplicationVersion("1.1.33")', read("src/main.cpp"))

    def test_tcp_documentation_describes_get_power(self):
        docs = read("docs/TCP API.md")
        self.assertIn("`getPower`", docs)
        self.assertIn("pwr[\"vsys\"].get_power()", docs)
        self.assertIn("pwr[\"vddio\"].get_power()", docs)
        self.assertIn('"vsys_power_mw"', docs)
        self.assertIn('"vddio_power_mw"', docs)


if __name__ == "__main__":
    unittest.main()
