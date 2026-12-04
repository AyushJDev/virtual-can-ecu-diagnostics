import threading
import time
import can
import cantools


class VirtualECU:
    """Simulates an automotive ECU transmitting periodic CAN telemetry and heartbeats."""

    def __init__(self, dbc_path: str, channel: str = "vcan_ecu", interface: str = "virtual"):
        self.db = cantools.database.load_file(dbc_path)
        self.telemetry_msg = self.db.get_message_by_name("ECU_Telemetry")
        self.heartbeat_msg = self.db.get_message_by_name("ECU_Heartbeat")

        self.bus = can.interface.Bus(channel=channel, interface=interface)
        self._stop_event = threading.Event()
        self._thread = None

        # Nominal operating values
        self.rpm = 2400.0
        self.coolant_temp = 85
        self.fault_flags = 0
        self.ecu_state = 1  # 0=INIT, 1=OK, 2=DEGRADED, 3=FAULT

        # Rolling counters
        self._alive_counter = 0
        self._heartbeat_counter = 0

        # Fault injection controls
        self.drop_heartbeat = False
        self.corrupt_checksum = False

    @staticmethod
    def compute_checksum(payload: bytearray) -> int:
        """Simple 8-bit modular checksum over bytes 0..6."""
        return sum(payload[:7]) & 0xFF

    def _send_telemetry(self):
        encoded = bytearray(
            self.telemetry_msg.encode(
                {
                    "EngineRPM": self.rpm,
                    "CoolantTemp": self.coolant_temp,
                    "FaultFlags": self.fault_flags,
                    "AliveCounter": self._alive_counter,
                    "Checksum": 0,
                }
            )
        )
        checksum = self.compute_checksum(encoded)
        if self.corrupt_checksum:
            checksum = (checksum ^ 0xFF) & 0xFF  # Flip all bits to simulate corruption
        encoded[7] = checksum

        msg = can.Message(
            arbitration_id=self.telemetry_msg.frame_id,
            data=bytes(encoded),
            is_extended_id=False,
        )
        self.bus.send(msg)
        self._alive_counter = (self._alive_counter + 1) % 16

    def _send_heartbeat(self):
        if self.drop_heartbeat:
            return
        encoded = self.heartbeat_msg.encode(
            {
                "ECU_State": self.ecu_state,
                "HeartbeatCounter": self._heartbeat_counter,
            }
        )
        msg = can.Message(
            arbitration_id=self.heartbeat_msg.frame_id,
            data=encoded,
            is_extended_id=False,
        )
        self.bus.send(msg)
        self._heartbeat_counter = (self._heartbeat_counter + 1) % 256

    def _run_loop(self):
        tick = 0
        while not self._stop_event.is_set():
            self._send_telemetry()
            if tick % 2 == 0:  # Heartbeat every 200 ms, Telemetry every 100 ms
                self._send_heartbeat()
            tick += 1
            time.sleep(0.1)

    def start(self):
        self._stop_event.clear()
        self._thread = threading.Thread(target=self._run_loop, daemon=True)
        self._thread.start()

    def stop(self):
        self._stop_event.set()
        if self._thread:
            self._thread.join(timeout=1.0)
        self.bus.shutdown()