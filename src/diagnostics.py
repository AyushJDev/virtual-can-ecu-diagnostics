import logging
import os
import time
import can
import cantools

os.makedirs("logs", exist_ok=True)

logger = logging.getLogger("ecu_diagnostics")
logger.setLevel(logging.INFO)
if not logger.handlers:
    fh = logging.FileHandler("logs/diagnostic_report.log", mode="a")
    fh.setFormatter(logging.Formatter("%(asctime)s | %(levelname)s | %(message)s"))
    logger.addHandler(fh)


class ECUDiagnosticMonitor:
    """Listens on a CAN bus, decodes DBC frames, and checks diagnostic rules."""

    RPM_RANGE = (0.0, 6500.0)
    COOLANT_TEMP_RANGE = (-20, 115)  # degC safe operating bounds

    def __init__(self, dbc_path: str, channel: str = "vcan_ecu", interface: str = "virtual"):
        self.db = cantools.database.load_file(dbc_path)
        self.bus = can.interface.Bus(channel=channel, interface=interface)

    @staticmethod
    def verify_checksum(data: bytes) -> bool:
        return (sum(data[:7]) & 0xFF) == data[7]

    def receive_frame(self, target_id: int, timeout: float = 0.5):
        """Wait up to `timeout` seconds for a specific CAN arbitration ID."""
        deadline = time.time() + timeout
        while time.time() < deadline:
            remaining = max(0.01, deadline - time.time())
            msg = self.bus.recv(timeout=remaining)
            if msg and msg.arbitration_id == target_id:
                return msg
        return None

    def decode_frame(self, msg: can.Message) -> dict:
        return self.db.decode_message(msg.arbitration_id, msg.data)

    def log_result(self, test_name: str, passed: bool, details: str):
        status = "PASS" if passed else "FAIL"
        logger.info(f"[{status}] {test_name} :: {details}")

    def close(self):
        self.bus.shutdown()