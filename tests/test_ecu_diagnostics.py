import os
import pytest
from src.virtual_ecu import VirtualECU
from src.diagnostics import ECUDiagnosticMonitor

DBC_PATH = os.path.join("dbc", "ecu_telemetry.dbc")
CHANNEL = "vcan_ecu_test"


@pytest.fixture
def test_bench():
    """Starts the Virtual ECU and Diagnostic Monitor on a shared virtual CAN bus."""
    monitor = ECUDiagnosticMonitor(DBC_PATH, channel=CHANNEL, interface="virtual")
    ecu = VirtualECU(DBC_PATH, channel=CHANNEL, interface="virtual")
    ecu.start()
    yield ecu, monitor
    ecu.stop()
    monitor.close()


def test_nominal_telemetry_within_bounds(test_bench):
    ecu, monitor = test_bench
    msg = monitor.receive_frame(target_id=0x100, timeout=0.5)
    assert msg is not None, "No ECU_Telemetry frame received"

    checksum_ok = monitor.verify_checksum(msg.data)
    signals = monitor.decode_frame(msg)

    rpm_ok = monitor.RPM_RANGE[0] <= signals["EngineRPM"] <= monitor.RPM_RANGE[1]
    temp_ok = monitor.COOLANT_TEMP_RANGE[0] <= signals["CoolantTemp"] <= monitor.COOLANT_TEMP_RANGE[1]
    no_faults = signals["FaultFlags"] == 0

    passed = all([checksum_ok, rpm_ok, temp_ok, no_faults])
    monitor.log_result("test_nominal_telemetry_within_bounds", passed, f"signals={signals}")

    assert checksum_ok, "Telemetry checksum mismatch"
    assert rpm_ok, f"RPM out of bounds: {signals['EngineRPM']}"
    assert temp_ok, f"CoolantTemp out of bounds: {signals['CoolantTemp']}"
    assert no_faults, f"Unexpected fault flags: {signals['FaultFlags']}"


def test_heartbeat_alive_and_incrementing(test_bench):
    ecu, monitor = test_bench
    hb1 = monitor.receive_frame(target_id=0x101, timeout=0.6)
    hb2 = monitor.receive_frame(target_id=0x101, timeout=0.6)

    assert hb1 is not None and hb2 is not None, "Heartbeat frame missing"
    d1 = monitor.decode_frame(hb1)
    d2 = monitor.decode_frame(hb2)

    incremented = ((d1["HeartbeatCounter"] + 1) % 256) == d2["HeartbeatCounter"]
    monitor.log_result("test_heartbeat_alive_and_incrementing", incremented, f"c1={d1}, c2={d2}")
    assert incremented, f"Heartbeat counter did not increment: {d1} -> {d2}"


def test_fault_injection_missing_heartbeat(test_bench):
    ecu, monitor = test_bench
    ecu.drop_heartbeat = True  # Inject missing heartbeat fault

    # Drain any buffered heartbeat before checking timeout
    monitor.receive_frame(target_id=0x101, timeout=0.15)
    msg = monitor.receive_frame(target_id=0x101, timeout=0.45)

    fault_detected = msg is None
    monitor.log_result(
        "test_fault_injection_missing_heartbeat",
        fault_detected,
        "Heartbeat timeout successfully detected" if fault_detected else "Unexpected heartbeat received",
    )
    assert fault_detected, "Diagnostic monitor failed to detect missing heartbeat"


def test_fault_injection_out_of_range_temperature(test_bench):
    ecu, monitor = test_bench
    ecu.coolant_temp = 135  # Inject overheat condition (> 115 degC limit)

    # Read a fresh frame after updating ECU state
    monitor.receive_frame(target_id=0x100, timeout=0.2)
    msg = monitor.receive_frame(target_id=0x100, timeout=0.5)
    assert msg is not None

    signals = monitor.decode_frame(msg)
    out_of_range = not (monitor.COOLANT_TEMP_RANGE[0] <= signals["CoolantTemp"] <= monitor.COOLANT_TEMP_RANGE[1])
    monitor.log_result("test_fault_injection_out_of_range_temperature", out_of_range, f"temp={signals['CoolantTemp']}")
    assert out_of_range, f"Expected out-of-range temperature fault, got {signals['CoolantTemp']}"


def test_fault_injection_checksum_error(test_bench):
    ecu, monitor = test_bench
    ecu.corrupt_checksum = True  # Inject checksum corruption

    monitor.receive_frame(target_id=0x100, timeout=0.2)
    msg = monitor.receive_frame(target_id=0x100, timeout=0.5)
    assert msg is not None

    checksum_failed = not monitor.verify_checksum(msg.data)
    monitor.log_result(
        "test_fault_injection_checksum_error",
        checksum_failed,
        f"raw_frame={msg.data.hex().upper()}",
    )
    assert checksum_failed, "Diagnostic monitor failed to catch corrupted checksum"