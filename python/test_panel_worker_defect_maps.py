from __future__ import annotations

import tempfile
import unittest
import logging
import sys
import types
from pathlib import Path
from unittest.mock import patch

from panel_worker import Worker


class FakeCornea:
    def __init__(self, panel_id: str = "04830377"):
        self.panel_id = panel_id

    def system_power_on(self):
        return True

    def get_rj1_chip_info_decoded(self):
        return {"unique_chip_id_str": self.panel_id}


class FakeCorneaPowerOffFailure:
    def __init__(self):
        self.logger = logging.getLogger(f"{__name__}.FakeCorneaPowerOffFailure")

    def system_power_off(self):
        self.logger.error("Failed to complete cornea_power_down. e=I2cNackError('NACK from slave')")


class FakeLoggerAdapter:
    def __init__(self, logger):
        self.logger = logger

    def error(self, message):
        self.logger.error(message)


class FakeCorneaPowerOffFailureWithLoggerAdapter(FakeCorneaPowerOffFailure):
    def __init__(self):
        self.logger = FakeLoggerAdapter(logging.getLogger(f"{__name__}.FakeCorneaPowerOffFailureWithLoggerAdapter"))


class FakeCorneaPowerOnFailure(FakeCornea):
    def __init__(self):
        super().__init__(panel_id="04830377")
        self.logger = logging.getLogger(f"{__name__}.FakeCorneaPowerOnFailure")

    def system_power_on(self):
        self.logger.error("Exception: NACK from slave. Failure to sequence power supplies.")
        return False


class FakeCorneaDemuraState(FakeCornea):
    cornea_serial = "RJ1-SERIAL"

    def rj1_get_demura_rlut_state(self):
        return {"demura_enabled": True, "rlut_enabled": False}


class FakeCorneaDemuraStateFailure(FakeCornea):
    cornea_serial = "RJ1-SERIAL"

    def rj1_get_demura_rlut_state(self):
        raise RuntimeError("state read NACK")


class FakeCorneaInitSuccess(FakeCorneaDemuraState):
    def __init__(self, **kwargs):
        super().__init__(panel_id="04830377")
        self.init_ok = True
        self.cornea_serial = str(kwargs.get("cornea_serial") or self.cornea_serial)
        self.state_vals = {"unique_chip_id_str": self.panel_id}


class FakeCorneaInitNack:
    def __init__(self, **kwargs):
        self.init_ok = False
        self.cornea_serial = str(kwargs.get("cornea_serial") or "LITE_TEST")
        logging.getLogger("ar_display_lab_lib.control_boards.cornea_rax720").error(
            "Exception: NACK @ 0x20. Failure to sequence power supplies."
        )


class DefectMapExportTests(unittest.TestCase):
    def test_successful_init_logs_decoded_demura_rlut_state(self):
        package = types.ModuleType("ar_display_lab_lib")
        package.__path__ = []
        control_boards = types.ModuleType("ar_display_lab_lib.control_boards")
        control_boards.__path__ = []
        cornea_module = types.ModuleType(
            "ar_display_lab_lib.control_boards.cornea_rax720"
        )
        cornea_module.CorneaRax720 = FakeCorneaInitSuccess

        modules = {
            "ar_display_lab_lib": package,
            "ar_display_lab_lib.control_boards": control_boards,
            "ar_display_lab_lib.control_boards.cornea_rax720": cornea_module,
        }
        worker = Worker()
        with patch.dict(sys.modules, modules), self.assertLogs(
            "panel_worker", level="INFO"
        ) as captured:
            result = worker.cmd_init({"cornea_index": 4})

        self.assertTrue(result["init_ok"])
        state_logs = [
            message for message in captured.output
            if "RJ1_DEMURA_RLUT_STATE " in message
        ]
        self.assertEqual(1, len(state_logs))
        self.assertIn("operation=init", state_logs[0])
        self.assertIn("instance=4", state_logs[0])
        self.assertIn("serial=RJ1-SERIAL", state_logs[0])
        self.assertIn("demura=true", state_logs[0])
        self.assertIn("rlut=false", state_logs[0])

    def test_demura_rlut_query_failure_warns_without_failing_power_on(self):
        worker = Worker()
        worker.cornea = FakeCorneaDemuraStateFailure()
        worker._cornea_index = 2

        with self.assertLogs("panel_worker", level="WARNING") as captured:
            result = worker.cmd_powerOn({})

        self.assertTrue(result["init_ok"])
        self.assertTrue(any(
            "RJ1_DEMURA_RLUT_STATE_QUERY_FAILED" in message
            and "instance=2" in message
            and "serial=RJ1-SERIAL" in message
            for message in captured.output
        ))

    def test_successful_power_on_logs_demura_rlut_state(self):
        worker = Worker()
        worker.cornea = FakeCorneaDemuraState()
        worker._cornea_index = 3

        with self.assertLogs("panel_worker", level="INFO") as captured:
            result = worker.cmd_powerOn({})

        self.assertTrue(result["init_ok"])
        self.assertTrue(any(
            "RJ1_DEMURA_RLUT_STATE operation=powerOn" in message
            and "instance=3" in message
            and "demura=true" in message
            and "rlut=false" in message
            for message in captured.output
        ))

    def test_init_classifies_panel_nack_as_non_retryable_hardware_failure(self):
        package = types.ModuleType("ar_display_lab_lib")
        package.__path__ = []
        control_boards = types.ModuleType("ar_display_lab_lib.control_boards")
        control_boards.__path__ = []
        cornea_module = types.ModuleType(
            "ar_display_lab_lib.control_boards.cornea_rax720"
        )
        cornea_module.CorneaRax720 = FakeCorneaInitNack

        modules = {
            "ar_display_lab_lib": package,
            "ar_display_lab_lib.control_boards": control_boards,
            "ar_display_lab_lib.control_boards.cornea_rax720": cornea_module,
        }
        worker = Worker()
        with patch.dict(sys.modules, modules):
            result = worker.cmd_init({"cornea_serial": ""})

        self.assertFalse(result["init_ok"])
        self.assertFalse(result["retryable"])
        self.assertEqual(result["failure_kind"], "HARDWARE_NOT_READY")
        self.assertIn("0x20", result["failure_reason"])

    def test_power_on_exports_defect_maps_once_after_panel_id_is_available(self):
        with tempfile.TemporaryDirectory() as tmp:
            worker = Worker()
            worker.cornea = FakeCornea()
            worker.cal_path = str(Path(tmp) / "hdf5_files")

            calls = []

            def fake_run(cmd, **kwargs):
                calls.append((cmd, kwargs))

                class Result:
                    returncode = 0
                    stdout = "ok"
                    stderr = ""

                return Result()

            with patch("panel_worker.subprocess.run", side_effect=fake_run):
                result = worker.cmd_powerOn({})
                panel = worker.cmd_getPanelId({})

            self.assertTrue(result["init_ok"])
            self.assertEqual(panel["panel_id"], "04830377")
            self.assertEqual(len(calls), 1)
            cmd, kwargs = calls[0]
            self.assertEqual(cmd[:3], [
                worker.python_exe,
                "-m",
                "ar_display_lab_lib.utilities.data_structures.hdf5_cal_file_updater",
            ])
            self.assertEqual(cmd[3], worker.cal_path)
            self.assertEqual(cmd[4], "04830377")
            self.assertEqual(cmd[5], "--get-defect-maps")
            self.assertEqual(
                Path(cmd[6]), Path(worker.cal_path) / "defect_maps" / "04830377"
            )
            self.assertTrue(kwargs["capture_output"])
            self.assertTrue(kwargs["text"])

    def test_configured_output_root_keeps_hdf5_input_local(self):
        with tempfile.TemporaryDirectory() as tmp:
            worker = Worker()
            worker.cornea = FakeCornea()
            worker.cal_path = str(Path(tmp) / "local_hdf5")
            worker.defect_map_output_root = str(Path(tmp) / "remote_share")

            def fake_run(cmd, **kwargs):
                class Result:
                    returncode = 0
                    stdout = "ok"
                    stderr = ""

                return Result()

            with patch("panel_worker.subprocess.run", side_effect=fake_run) as run:
                result = worker.cmd_powerOn({})

            cmd = run.call_args.args[0]
            self.assertEqual(cmd[3], worker.cal_path)
            self.assertEqual(
                Path(cmd[6]), Path(worker.defect_map_output_root) / "04830377"
            )
            self.assertEqual(
                Path(result["defect_maps"]["output_path"]), Path(cmd[6])
            )

    def test_defect_map_export_failure_does_not_fail_power_on(self):
        with tempfile.TemporaryDirectory() as tmp:
            worker = Worker()
            worker.cornea = FakeCornea()
            worker.cal_path = str(Path(tmp) / "hdf5_files")

            def fake_run(cmd, **kwargs):
                class Result:
                    returncode = 2
                    stdout = ""
                    stderr = "missing cal"

                return Result()

            with patch("panel_worker.subprocess.run", side_effect=fake_run):
                result = worker.cmd_powerOn({})

            self.assertTrue(result["init_ok"])
            self.assertFalse(result["defect_maps"]["ok"])
            self.assertIn("missing cal", result["defect_maps"]["error"])

    def test_empty_panel_id_blocks_power_on(self):
        worker = Worker()
        worker.cornea = FakeCornea(panel_id="")

        with self.assertRaisesRegex(RuntimeError, "empty Panel ID"):
            worker.cmd_powerOn({})

    def test_power_on_reports_sequence_failure_when_rax_lib_returns_init_not_ok(self):
        worker = Worker()
        worker.cornea = FakeCorneaPowerOnFailure()

        with self.assertRaisesRegex(RuntimeError, "Failure to sequence power supplies"):
            worker.cmd_powerOn({})

    def test_power_off_reports_failure_when_rax_lib_only_logs_cornea_power_down_error(self):
        worker = Worker()
        worker.cornea = FakeCorneaPowerOffFailure()

        with self.assertRaisesRegex(RuntimeError, "Failed to complete cornea_power_down"):
            worker.cmd_powerOff({})

    def test_power_off_capture_supports_logger_adapter(self):
        worker = Worker()
        worker.cornea = FakeCorneaPowerOffFailureWithLoggerAdapter()

        with self.assertRaisesRegex(RuntimeError, "Failed to complete cornea_power_down"):
            worker.cmd_powerOff({})


if __name__ == "__main__":
    unittest.main()
