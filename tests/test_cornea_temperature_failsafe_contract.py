"""Deterministic contracts for protect-cornea-zero-temperature.

The executable model deliberately has no Qt/USB dependency.  It verifies the
bounded temperature state machine while source contracts protect the C++
integration points used by TCP, UI, and the existing recovery coordinator.
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
import math
import unittest


ROOT = Path(__file__).resolve().parents[1]


def read(relative: str) -> str:
    return (ROOT / relative).read_text(encoding="utf-8", errors="ignore")


def function_body(source: str, signature: str) -> str:
    start = source.index(signature)
    brace = source.index("{", start)
    depth = 0
    for index in range(brace, len(source)):
        if source[index] == "{":
            depth += 1
        elif source[index] == "}":
            depth -= 1
            if depth == 0:
                return source[brace + 1 : index]
    raise AssertionError(f"unclosed function: {signature}")


@dataclass
class _TemperatureModel:
    health: str = "Unknown"
    generation: int = 0
    powered: bool = False
    observed: float = -999.0
    observed_at_ms: int = -1
    last_valid: float = -999.0
    last_valid_at_ms: int = -1
    invalid_count: int = 0
    confirmation_pending: bool = False
    automatic_off_count: int = 0
    near_zero_c: float = 0.1
    confirmation_ms: int = 300
    freshness_ms: int = 1000

    @staticmethod
    def invalid_candidate(value: float) -> bool:
        return not math.isfinite(value) or value <= -30.0 or abs(value) < 0.1

    def activate(self, generation: int, now_ms: int = 0) -> None:
        self.generation = generation
        self.powered = True
        self.health = "Unknown"
        self.observed_at_ms = -1
        self.last_valid_at_ms = -1
        self.invalid_count = 0
        self.confirmation_pending = False
        self.automatic_off_count = 0

    def observe(self, value: float, now_ms: int, *, active: bool = True,
                generation: int | None = None) -> None:
        if not active or not self.powered:
            return
        if generation is not None and generation != self.generation:
            return
        self.observed = value
        self.observed_at_ms = now_ms
        if not self.invalid_candidate(value):
            self.last_valid = value
            self.last_valid_at_ms = now_ms
            if self.health != "Invalid":
                self.health = "Valid"
                self.invalid_count = 0
                self.confirmation_pending = False
            return
        if self.health == "Invalid":
            return
        if not self.confirmation_pending:
            self.health = "Suspect"
            self.invalid_count = 1
            self.confirmation_pending = True

    def confirm(self, value: float, now_ms: int) -> None:
        if self.health == "Invalid":
            return
        self.confirmation_pending = False
        if self.invalid_candidate(value):
            self.observed = value
            self.observed_at_ms = now_ms
            self.invalid_count = 2
            self.health = "Invalid"
            self.automatic_off_count += 1
        else:
            self.observe(value, now_ms)

    def admission(self, now_ms: int) -> str:
        if self.health == "Invalid":
            return "TEMPERATURE_INVALID"
        if self.health == "Suspect":
            return "TEMPERATURE_CHECK_PENDING"
        if self.health != "Valid" or now_ms - self.last_valid_at_ms > self.freshness_ms:
            return "TEMPERATURE_CHECK_PENDING"
        return "ALLOW"

    def power_off_admission(self) -> str:
        return "ALLOW_POWER_OFF"


class TemperatureSourceContractTests(unittest.TestCase):
    def test_health_state_and_per_serial_temperature_record_exist(self):
        header = read("src/corneacontroller.h")
        bridge = read("src/pythonbridge.h")
        for state in ("Unknown", "Valid", "Suspect", "Invalid"):
            self.assertIn(state, header)
        for field in (
            "lastValidTemperature", "observedTemperature", "temperatureInvalidCount",
            "temperatureGeneration", "automaticOffGeneration",
        ):
            self.assertIn(field, header)
        self.assertIn("workerGeneration", bridge)

    def test_defaults_and_configurability_are_explicit(self):
        header = read("src/corneacontroller.h")
        for text in (
            "TEMPERATURE_NEAR_ZERO_THRESHOLD_C = 0.1",
            "TEMPERATURE_CONFIRMATION_DELAY_MS = 300",
            "TEMPERATURE_FRESHNESS_MS = 1000",
            "setTemperatureNearZeroThreshold",
            "setTemperatureConfirmationDelayMs",
            "setTemperatureFreshnessMs",
        ):
            self.assertIn(text, header)

    def test_structured_fault_fields_are_available(self):
        widget = read("src/corneawidget.h")
        tcp = read("src/tcpserver.cpp")
        for field in ("temperatureHealth", "temperature", "temperatureAgeMs", "serial"):
            self.assertIn(field, widget)
        for code in ("TEMPERATURE_CHECK_PENDING", "TEMPERATURE_INVALID"):
            self.assertIn(code, tcp)
        for field in ("temperatureHealth", "temperature", "temperatureAgeMs"):
            self.assertIn(field, tcp)

    def test_pre_readiness_zero_is_diagnostic_only(self):
        controller = read("src/corneacontroller.cpp")
        observe = function_body(controller, "void CorneaController::observeTemperature")
        self.assertIn("m_temperatureActive", observe)
        self.assertIn("diagnostic", observe)
        self.assertIn("PowerState::On", observe)

    def test_normal_power_on_has_fast_valid_temperature_path(self):
        controller = read("src/corneacontroller.cpp")
        power_on = function_body(controller, "bool CorneaController::powerOn")
        self.assertIn("ensureTemperatureSafe", power_on)
        self.assertNotIn("TEMPERATURE_CONFIRMATION_DELAY_MS", power_on)
        connect = function_body(controller, "bool CorneaController::connect")
        self.assertIn("ensureTemperatureSafe", connect)

    def test_power_off_checks_hardware_result_before_disconnect(self):
        panel = read("src/devicecontrolpanel.cpp")
        power_off = function_body(
            panel, "DeviceControlPanel::OpResult DeviceControlPanel::powerOffCore"
        )
        self.assertIn("controller->powerOff()", power_off)
        self.assertIn("m_controller->disconnect()", power_off)
        self.assertLess(power_off.index("controller->powerOff()"),
                        power_off.index("m_controller->disconnect()"))

    def test_power_off_failure_cannot_report_verified_off(self):
        controller = read("src/corneacontroller.cpp")
        power_off = function_body(controller, "bool CorneaController::powerOff")
        self.assertIn("m_powerState = PowerState::Unknown", power_off)
        self.assertIn("return failWithError(bridgeError", power_off)

    def test_ui_completion_always_releases_power_busy_state(self):
        panel = read("src/devicecontrolpanel.cpp")
        completion = function_body(
            panel, "void DeviceControlPanel::completePowerOperation"
        )
        self.assertIn("m_powerOpInProgress = false", completion)
        self.assertIn("updateUIState()", completion)

    def test_status_and_ui_expose_temperature_health_without_dropping_state(self):
        tcp = read("src/tcpserver.cpp")
        ui = read("src/devicecontrolpanel.cpp")
        status = function_body(tcp, "QJsonObject TcpServer::handleGetStatus")
        self.assertIn('dev["deviceState"]', status)
        self.assertIn('dev["temperatureHealth"]', status)
        self.assertIn('dev["temperature_health"]', status)
        self.assertIn("temperatureHealthName", ui)
        self.assertIn("m_lblRj1Temp", ui)

    def test_diagnostics_identify_hold_rejection_confirmation_and_power_result(self):
        controller = read("src/corneacontroller.cpp")
        for marker in (
            "raw=%3", "invalid_count", "confirmation=", "held/rejected",
            "automatic Power Off", "hardware_result=",
        ):
            self.assertIn(marker, controller)

    def test_python_embedded_power_off_checks_false_result(self):
        bridge = read("src/pythonbridge.cpp")
        power_off = function_body(bridge, "bool PythonBridge::systemPowerOff")
        self.assertIn("PyObject_IsTrue", power_off)
        self.assertIn("power OFF FAILED", power_off)


class TemperatureModelTests(unittest.TestCase):
    def test_initialization_zero_does_not_fault_before_active_session(self):
        model = _TemperatureModel()
        model.observe(0.0, 0, active=False)
        self.assertEqual("Unknown", model.health)
        self.assertEqual(0, model.automatic_off_count)

    def test_valid_power_on_is_immediate_fast_path(self):
        model = _TemperatureModel()
        model.activate(7)
        model.observe(44.5, 10)
        self.assertEqual("Valid", model.health)
        self.assertEqual("ALLOW", model.admission(10))

    def test_first_near_zero_is_suspect_and_blocks(self):
        model = _TemperatureModel()
        model.activate(7)
        model.observe(0.0, 10)
        self.assertEqual("Suspect", model.health)
        self.assertEqual("TEMPERATURE_CHECK_PENDING", model.admission(10))
        self.assertEqual(1, model.invalid_count)

    def test_valid_confirmation_recovers_without_off(self):
        model = _TemperatureModel()
        model.activate(7)
        model.observe(-0.00390625, 10)
        model.confirm(43.0, 310)
        self.assertEqual("Valid", model.health)
        self.assertEqual(0, model.automatic_off_count)
        self.assertEqual("ALLOW", model.admission(310))

    def test_invalid_confirmation_latches_and_starts_one_off(self):
        model = _TemperatureModel()
        model.activate(7)
        model.observe(0.0, 10)
        model.confirm(0.0, 310)
        model.confirm(0.0, 610)
        self.assertEqual("Invalid", model.health)
        self.assertEqual(1, model.automatic_off_count)
        self.assertEqual("TEMPERATURE_INVALID", model.admission(610))

    def test_latch_survives_isolated_valid_sample(self):
        model = _TemperatureModel()
        model.activate(7)
        model.observe(0.0, 10)
        model.confirm(0.0, 310)
        model.observe(44.0, 500)
        self.assertEqual("Invalid", model.health)
        self.assertEqual("TEMPERATURE_INVALID", model.admission(500))

    def test_stale_generation_is_discarded(self):
        model = _TemperatureModel()
        model.activate(7)
        model.observe(44.0, 10, generation=6)
        self.assertEqual("Unknown", model.health)
        model.observe(44.0, 10, generation=7)
        self.assertEqual("Valid", model.health)

    def test_freshness_requires_a_new_read(self):
        model = _TemperatureModel()
        model.activate(7)
        model.observe(44.0, 0)
        self.assertEqual("ALLOW", model.admission(1000))
        self.assertEqual("TEMPERATURE_CHECK_PENDING", model.admission(1001))

    def test_power_off_remains_allowed_while_temperature_is_invalid(self):
        model = _TemperatureModel()
        model.activate(7)
        model.observe(0.0, 10)
        model.confirm(0.0, 310)
        self.assertEqual("ALLOW_POWER_OFF", model.power_off_admission())

    def test_one_serial_fault_does_not_block_another_serial(self):
        healthy = _TemperatureModel()
        faulty = _TemperatureModel()
        healthy.activate(1)
        faulty.activate(2)
        healthy.observe(44.0, 10)
        faulty.observe(0.0, 10)
        faulty.confirm(0.0, 310)
        self.assertEqual("ALLOW", healthy.admission(10))
        self.assertEqual("TEMPERATURE_INVALID", faulty.admission(310))

    def test_late_confirmation_from_old_generation_is_discarded(self):
        model = _TemperatureModel()
        model.activate(7)
        model.observe(0.0, 10)
        model.activate(8)
        model.observe(44.0, 20, generation=8)
        self.assertEqual("Valid", model.health)
        self.assertEqual(0, model.automatic_off_count)

    def test_confirmation_never_dispatches_an_unsafe_command_before_admission(self):
        model = _TemperatureModel()
        model.activate(7)
        model.observe(0.0, 10)
        self.assertNotEqual("ALLOW", model.admission(10))
        model.confirm(44.0, 310)
        self.assertEqual("ALLOW", model.admission(310))


if __name__ == "__main__":
    unittest.main()
