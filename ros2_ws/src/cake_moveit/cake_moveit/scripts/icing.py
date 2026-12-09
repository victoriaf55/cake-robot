"""Acknowledged serial icing control with a background watchdog heartbeat."""

import threading
import time


class SerialIcing:
    """Control icing_stepper firmware; any communication fault latches locally."""

    # Track the serial link, watchdog thread, and first persistent error.
    def __init__(self, transport):
        self.transport = transport
        self.error = None
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread = None

    @classmethod
    def connect(cls, port):
        """Open USB serial, allow board reset, and verify firmware before moving."""
        if not port:
            raise ValueError('serial_port is required for serial icing')
        try:
            import serial
        except ImportError as exc:
            raise ValueError('Serial icing requires python3-serial (pyserial)') from exc
        device = cls(serial.Serial(port, 115200, timeout=0.3, write_timeout=0.3))
        try:
            time.sleep(2.0)  # Many Arduino boards reset when their port opens.
            device.transport.reset_input_buffer()
            if not device._request('HELLO') or not device.set_enabled(False):
                raise ValueError(f'Stepper handshake failed: {device.error}')
            device._thread = threading.Thread(target=device._heartbeat, daemon=True)
            device._thread.start()
            return device
        except BaseException:
            device.close()
            raise

    # Send one newline-delimited command and require its matching ACK response.
    def _request(self, command):
        with self._lock:
            # Refuse new motion after a fault while still allowing an OFF attempt.
            if self.error and command != 'OFF':
                return False
            try:
                self.transport.write((command + '\n').encode('ascii'))
                reply = self.transport.readline().decode('ascii').strip()
                if reply != 'ACK ' + command:
                    raise OSError(f'{command}: expected ACK, received {reply!r}')
                return True
            except (OSError, UnicodeError) as exc:
                self.error = str(exc)
                return False

    def set_enabled(self, enabled):
        """Return only after firmware acknowledges the requested state."""
        return self._request('ON' if enabled else 'OFF')

    def set_rate(self, millimeters_per_second):
        """Set a fixed physical plunger rate before drawing."""
        value = float(millimeters_per_second)
        if not 0.05 <= value <= 5.0:
            raise ValueError('plunger speed must be between 0.05 and 5.0 mm/s')
        return self._request(f'RATE {value:.3f}')

    # Refresh the Arduino watchdog until shutdown or a communication failure.
    def _heartbeat(self):
        # A 200 ms heartbeat remains comfortably below the 750 ms firmware limit.
        while not self._stop.wait(0.2):
            if not self._request('PING'):
                self.set_enabled(False)
                return

    def close(self):
        """Try OFF even after faults, stop heartbeat, then close the port."""
        self._stop.set()
        if self._thread is not None:
            self._thread.join()
        try:
            self.set_enabled(False)
        finally:
            self.transport.close()
