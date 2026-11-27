import logging
import socket
import threading
import time

logger = logging.getLogger(__name__)


class RobotiqGripper:
    def __init__(self, host: str, port: int = 63352, timeout: float = 2.0):
        self.host = host
        self.port = port
        self.timeout = timeout
        self._sock: socket.socket | None = None
        self._io_lock = threading.Lock()

    # ---------------------------------------------------------------- raw protocol
    def connect(self) -> None:
        self._sock = socket.create_connection((self.host, self.port), timeout=self.timeout)
        self._sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)

    def disconnect(self) -> None:
        if self._sock is not None:
            try:
                self._sock.close()
            finally:
                self._sock = None

    def _transact(self, cmd: str) -> str:
        if self._sock is None:
            raise ConnectionError("Robotiq gripper socket is not connected")
        with self._io_lock:
            self._sock.sendall((cmd + "\n").encode())
            data = b""
            while not (data.endswith(b"\n") or data == b"ack"):
                chunk = self._sock.recv(1024)
                if not chunk:
                    raise ConnectionError("Robotiq gripper socket closed by the controller")
                data += chunk
        return data.decode().strip()

    def set_vars(self, **kv: int) -> None:
        cmd = "SET " + " ".join(f"{k} {int(v)}" for k, v in kv.items())
        reply = self._transact(cmd)
        if reply != "ack":
            raise RuntimeError(f"Robotiq '{cmd}' answered '{reply}'")

    def get_var(self, name: str) -> int:
        reply = self._transact(f"GET {name}")
        key, value = reply.split()
        if key != name:
            raise RuntimeError(f"Robotiq 'GET {name}' answered '{reply}'")
        return int(value)

    # ---------------------------------------------------------------- helpers
    def is_active(self) -> bool:
        return self.get_var("STA") == 3

    def activate(self, timeout: float = 10.0) -> None:
        """Reset + activate. NOTE: activation makes the fingers travel fully open/closed once."""
        self.set_vars(ACT=0, ATR=0)
        t0 = time.monotonic()
        while self.get_var("ACT") != 0 or self.get_var("STA") != 0:
            self.set_vars(ACT=0, ATR=0)
            if time.monotonic() - t0 > timeout:
                raise TimeoutError("Robotiq reset timed out")
            time.sleep(0.05)
        self.set_vars(ACT=1)
        while not self.is_active():
            if time.monotonic() - t0 > timeout:
                raise TimeoutError("Robotiq activation timed out")
            time.sleep(0.05)

    def move(self, pos: int, speed: int, force: int) -> None:
        self.set_vars(POS=_clip255(pos), SPE=_clip255(speed), FOR=_clip255(force), GTO=1)

    def position(self) -> int:
        return self.get_var("POS")


class GripperWorker:
    def __init__(self, gripper: RobotiqGripper, speed: int, force: int, deadband: int, rate_hz: float):
        self.gripper = gripper
        self.speed = speed
        self.force = force
        self.deadband = deadband
        self.period = 1.0 / rate_hz
        self._target: int | None = None
        self._sent: int | None = None
        self._measured: int = 0
        self._error: BaseException | None = None
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

    def start(self) -> None:
        self._measured = self.gripper.position()
        self._thread = threading.Thread(target=self._run, name="robotiq-2f85", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)

    def set_target(self, pos_0_255: int) -> None:
        with self._lock:
            self._target = _clip255(pos_0_255)

    @property
    def measured(self) -> int:
        return self._measured

    @property
    def error(self) -> BaseException | None:
        return self._error

    def _run(self) -> None:
        try:
            while not self._stop.is_set():
                t0 = time.monotonic()
                with self._lock:
                    target = self._target
                if target is not None and (self._sent is None or abs(target - self._sent) >= self.deadband):
                    self.gripper.move(target, self.speed, self.force)
                    self._sent = target
                self._measured = self.gripper.position()
                time.sleep(max(0.0, self.period - (time.monotonic() - t0)))
        except BaseException as e:  # surfaced to the main thread through `error`
            logger.exception("Robotiq gripper thread stopped")
            self._error = e


def _clip255(v: float) -> int:
    return int(min(255, max(0, round(v))))