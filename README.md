# Virtual CAN ECU Diagnostics

A Python-based Hardware-in-the-Loop (HIL) style virtual CAN bus test bench that simulates an automotive Electronic Control Unit (ECU), decodes DBC-defined telemetry and heartbeat frames, validates operating bounds and frame checksums, and executes automated fault-injection diagnostics using `python-can`, `cantools`, and `pytest`.

## Features

- **Hardware-Free Virtual CAN Bus**: Uses `python-can`'s `virtual` interface (`vcan_ecu` / `vcan_ecu_test`), requiring no physical CAN adapter or kernel SocketCAN setup.
- **DBC-Driven Frame Encoding & Decoding**: Parses `dbc/ecu_telemetry.dbc` with `cantools` for strict signal scaling, offsets, bit layouts, and bounds.
- **Periodic ECU Simulation (`VirtualECU`)**:
  - Transmits `ECU_Telemetry` (`0x100`) every **100 ms** with rolling 4-bit `AliveCounter` (`0..15`) and an 8-bit modular checksum (`sum(payload[:7]) & 0xFF`).
  - Transmits `ECU_Heartbeat` (`0x101`) every **200 ms** with `ECU_State` (`0=INIT, 1=OK, 2=DEGRADED, 3=FAULT`) and rolling 8-bit `HeartbeatCounter` (`0..255`).
- **Deterministic Fault Injection**:
  - Missing heartbeat injection (`drop_heartbeat = True`).
  - Telemetry checksum corruption (`corrupt_checksum = True`, bitwise XOR `0xFF`).
  - Out-of-bounds signal simulation (e.g., `coolant_temp = 135` °C).
- **Automated Diagnostic Monitor (`ECUDiagnosticMonitor`)**:
  - Verifies frame checksums and checks signal limits (`EngineRPM`: `0.0..6500.0` rpm, `CoolantTemp`: `-20..115` °C).
  - Logs structured `[PASS]` / `[FAIL]` diagnostic results to `logs/diagnostic_report.log`.

## Directory Layout

```text
virtual-can-ecu-diagnostics/
├── dbc/
│   └── ecu_telemetry.dbc         # CAN database (0x100 ECU_Telemetry, 0x101 ECU_Heartbeat)
├── src/
│   ├── __init__.py
│   ├── virtual_ecu.py            # VirtualECU background transmitter & fault injector
│   └── diagnostics.py            # ECUDiagnosticMonitor frame receiver, rules, & file logger
├── tests/
│   └── test_ecu_diagnostics.py   # Pytest suite with 5 nominal & fault-injection test cases
├── requirements.txt              # Project dependencies (python-can, cantools, pytest)
├── .gitignore
└── README.md
```

> **Note:** Running the test suite creates `logs/diagnostic_report.log` at runtime; `logs/` is excluded in `.gitignore` so test artifacts are not committed.

## DBC Message & Signal Reference

Defined in `dbc/ecu_telemetry.dbc` (`ECU` → `Tester`, standard 11-bit CAN IDs, Intel/little-endian unsigned signals):

### `0x100` (`256`) — `ECU_Telemetry` (DLC: 8 bytes, 100 ms period)

| Signal | Start Bit | Length (bits) | Byte Order | Scale | Offset | Min | Max | Unit | Description |
| --- | :---: | :---: | --- | :---: | :---: | :---: | :---: | --- | --- |
| `EngineRPM` | 0 | 16 | Little-endian (`@1+`) | `0.25` | `0` | `0` | `8000` | `rpm` | Engine speed (safe limit: `0.0–6500.0` rpm) |
| `CoolantTemp` | 16 | 8 | Little-endian (`@1+`) | `1` | `-40` | `-40` | `215` | `degC` | Engine coolant temperature (safe limit: `-20–115` °C) |
| `FaultFlags` | 24 | 8 | Little-endian (`@1+`) | `1` | `0` | `0` | `255` | — | Bitmask of ECU fault flags (`0` = no faults) |
| `AliveCounter` | 32 | 4 | Little-endian (`@1+`) | `1` | `0` | `0` | `15` | — | 4-bit rolling sequence counter |
| `Checksum` | 56 | 8 | Little-endian (`@1+`) | `1` | `0` | `0` | `255` | — | 8-bit modular sum over bytes `0..6` (`sum(data[:7]) & 0xFF`) |

### `0x101` (`257`) — `ECU_Heartbeat` (DLC: 2 bytes, 200 ms period)

| Signal | Start Bit | Length (bits) | Byte Order | Scale | Offset | Min | Max | Unit | Description |
| --- | :---: | :---: | --- | :---: | :---: | :---: | :---: | --- | --- |
| `ECU_State` | 0 | 8 | Little-endian (`@1+`) | `1` | `0` | `0` | `3` | — | ECU operating state (`0=INIT`, `1=OK`, `2=DEGRADED`, `3=FAULT`) |
| `HeartbeatCounter` | 8 | 8 | Little-endian (`@1+`) | `1` | `0` | `0` | `255` | — | 8-bit rolling heartbeat counter |

## Setup & Running Tests

### 1. Create a Virtual Environment & Install Dependencies

```bash
git clone https://github.com/AyushJDev/virtual-can-ecu-diagnostics.git
cd virtual-can-ecu-diagnostics
python3 -m venv venv
source venv/bin/activate
pip install -r requirements.txt
```

Dependencies listed in `requirements.txt`:
- `python-can>=4.6.0`
- `cantools>=45.0.0`
- `pytest>=9.0.0`

### 2. Run the Diagnostic Test Suite

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python -m pytest -v
```

> **ROS 2 Environments:** On machines with ROS 2 (such as ROS 2 Humble) sourced in the shell, `PYTHONPATH` includes system ROS 2 Python packages and external pytest plugins may be auto-loaded across environments. Setting `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1` disables external pytest plugin auto-loading so only built-in pytest functionality is used in isolation. On systems without external conflicting plugins, `python -m pytest -v` also works directly.

## Test Cases

All 5 automated test cases in `tests/test_ecu_diagnostics.py` spin up a shared `test_bench` fixture (`VirtualECU` + `ECUDiagnosticMonitor` on `channel="vcan_ecu_test"`):

1. **`test_nominal_telemetry_within_bounds`** — Captures an `ECU_Telemetry` (`0x100`) frame within `0.5` s, validates its checksum, and asserts `EngineRPM` ∈ `[0.0, 6500.0]`, `CoolantTemp` ∈ `[-20, 115]`, and `FaultFlags == 0`.
2. **`test_heartbeat_alive_and_incrementing`** — Captures two consecutive `ECU_Heartbeat` (`0x101`) frames (within `0.6` s each) and asserts `HeartbeatCounter` increments modulo `256`.
3. **`test_fault_injection_missing_heartbeat`** — Sets `ecu.drop_heartbeat = True`, drains any buffered `0x101` frame, and asserts that no heartbeat arrives within `0.45` s (verifying timeout detection).
4. **`test_fault_injection_out_of_range_temperature`** — Injects `ecu.coolant_temp = 135` (above the `115` °C limit), captures a fresh `0x100` frame, and asserts the monitor detects the out-of-range coolant temperature fault.
5. **`test_fault_injection_checksum_error`** — Sets `ecu.corrupt_checksum = True` (XORs byte 7 with `0xFF`), captures a fresh `0x100` frame, and asserts `verify_checksum(msg.data)` fails.

## Sample Log Output

Each test run appends structured records to `logs/diagnostic_report.log`:

```text
2026-12-04 23:36:36,995 | INFO | [PASS] test_nominal_telemetry_within_bounds :: signals={'EngineRPM': 2400.0, 'CoolantTemp': 85, 'FaultFlags': 0, 'AliveCounter': 0, 'Checksum': 34}
2026-12-04 23:36:37,304 | INFO | [PASS] test_heartbeat_alive_and_incrementing :: c1={'ECU_State': 1, 'HeartbeatCounter': 0}, c2={'ECU_State': 1, 'HeartbeatCounter': 1}
2026-12-04 23:36:37,865 | INFO | [PASS] test_fault_injection_missing_heartbeat :: Heartbeat timeout successfully detected
2026-12-04 23:36:38,026 | INFO | [PASS] test_fault_injection_out_of_range_temperature :: temp=135
2026-12-04 23:36:38,236 | INFO | [PASS] test_fault_injection_checksum_error :: raw_frame=80257D00010000DC
```
