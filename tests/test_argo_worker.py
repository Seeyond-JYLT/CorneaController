"""Argo worker contract for serial binding and verified DUT removal."""

import importlib
from pathlib import Path
import sys
from types import ModuleType, SimpleNamespace
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "python"))
Worker = importlib.import_module("panel_worker").Worker


class ArgoWorkerTests(unittest.TestCase):
    def setUp(self):
        self.worker = Worker()
        self.board = Mock(board_serial="ARGO001", logger=None)
        module_name = "ar_display_lab_lib.control_boards.argo_rax720"
        module = ModuleType(module_name)
        self.constructor = module.ArgoRax720 = Mock(return_value=self.board)
        self.addCleanup(patch.stopall)
        patch.dict(sys.modules, {module_name: module}).start()
        self.args = {
            "board_type": "argo",
            "cornea_serial": "ARGO001",
            "hardware_variant": "V25LV1",
        }

    def test_init_only_binds_requested_board_and_disables_automatic_flashing(self):
        self.assertTrue(self.worker.cmd_init(self.args)["init_ok"])
        self.constructor.assert_called_once_with(
            board_serial="ARGO001", hardware_variant="V25LV1", cal_path=None,
            init_board=False, auto_flash_firmware=False,
        )
        self.board.system_power_on.assert_not_called()

    def test_serial_mismatch_closes_candidate(self):
        self.board.board_serial = "OTHER"
        with self.assertRaisesRegex(RuntimeError, "SERIAL_MISMATCH"):
            self.worker.cmd_init(self.args)
        self.board.close.assert_called_once()
        self.assertIsNone(self.worker.cornea)

    def test_failure_still_allows_verified_power_off_and_fresh_variant(self):
        self.worker.cmd_init(self.args)
        self.board.system_power_on.side_effect = RuntimeError("DUT fault")
        with self.assertRaisesRegex(RuntimeError, "DUT fault"):
            self.worker.cmd_powerOn({})

        for result in (None, SimpleNamespace(safe_to_remove=False),
                       SimpleNamespace(safe_to_remove=1)):
            with self.subTest(result=result):
                self.board.prepare_for_dut_swap.return_value = result
                with self.assertRaisesRegex(RuntimeError, "DUT_REMOVAL_UNCONFIRMED"):
                    self.worker.cmd_powerOff({})

        self.board.prepare_for_dut_swap.side_effect = TimeoutError("discharge timed out")
        with self.assertRaises(TimeoutError):
            self.worker.cmd_powerOff({})

        self.board.prepare_for_dut_swap.side_effect = None
        self.board.prepare_for_dut_swap.return_value = SimpleNamespace(safe_to_remove=True)
        self.assertEqual(self.worker.cmd_powerOff({}), {"safe_to_remove": True})
        confirmations = self.board.prepare_for_dut_swap.call_count
        self.worker.cmd_reset({})
        self.board.close.assert_called_once()
        self.assertEqual(self.board.prepare_for_dut_swap.call_count, confirmations)

        next_board = Mock(board_serial="ARGO001", logger=None)
        self.constructor.return_value = next_board
        self.worker.cmd_init({**self.args, "hardware_variant": "F43V3"})
        self.assertIs(self.worker.cornea, next_board)
        self.assertEqual(self.constructor.call_args.kwargs["hardware_variant"], "F43V3")


if __name__ == "__main__":
    unittest.main()
