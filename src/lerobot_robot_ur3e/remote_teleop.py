import logging
import threading
import time
from queue import Empty

from lerobot.teleoperators.teleoperator import Teleoperator
from lerobot.transport.zenoh import ZenohConfig, ZenohTransport
from lerobot.utils.decorators import check_if_already_connected, check_if_not_connected


from .config_remote_teleop import RemoteTeleopConfig
from .wire import MalformedMessage, action_key, decode_action, presence_key

logger = logging.getLogger(__name__)

class RemoteTeleop(Teleoperator):
    config_class = RemoteTeleopConfig
    name = "remote_teleop"

    def __init__(self, config: RemoteTeleopConfig):
        super().__init__(config)
        self.config = config
        self._transport: ZenohTransport | None = None
        self._actions = None
        self._presence = None
        self._thread: threading.Thread | None = None
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._error: BaseException | None = None

        self._latest: dict[str, float] | None = None
        self._keys: frozenset[str] | None = None
        self._seq = -1
        self._t_rx = 0.0  # monotonic receive time of the latest accepted action
        self._leader_alive = False
        self._stale = False
        self.stats = {"received": 0, "out_of_order": 0, "rejected": 0, "max_gap_s": 0.0, "latency_s": None}
        self._t_stats = 0.0

    # ------------------------------------------------------------------ features
    @property
    def action_features(self) -> dict[str, type]:
        # Learned from the first message; lerobot's teleoperate/record take dataset features from the robot.
        return dict.fromkeys(sorted(self._keys), float) if self._keys else {}

    @property
    def feedback_features(self) -> dict[str, type]:
        return {}

    @property
    def is_connected(self) -> bool:
        return self._transport is not None

    @property
    def is_calibrated(self) -> bool:
        return True  # the operator machine owns the leader calibration

    def calibrate(self) -> None:
        pass

    def configure(self) -> None:
        pass

    # ------------------------------------------------------------------ lifecycle
    @check_if_already_connected
    def connect(self, calibrate: bool = True) -> None:
        cfg = self.config
        transport = ZenohTransport(
            ZenohConfig(
                mode=cfg.mode,
                connect_endpoints=cfg.connect_endpoints,
                listen_endpoints=cfg.listen_endpoints if cfg.mode == "peer" else [],
                config_file=cfg.zenoh_config_file,
                max_payload_bytes=64 * 1024,
            )
        ).open()
        try:
            self._actions = transport.subscribe(action_key(cfg.key_prefix), capacity=256)
            self._presence = transport.subscribe_liveliness(presence_key(cfg.key_prefix))
        except BaseException:
            transport.close()
            raise
        self._transport = transport
        self._stop.clear()
        self._thread = threading.Thread(target=self._rx_loop, name="remote-teleop-rx", daemon=True)
        self._thread.start()

        where = cfg.listen_endpoints if cfg.mode == "peer" else cfg.connect_endpoints
        logger.info(f"Waiting up to {cfg.wait_for_leader_s:.0f} s for leader actions on {where} ...")
        deadline = time.monotonic() + cfg.wait_for_leader_s
        while self._latest is None:
            if self._error is not None or time.monotonic() > deadline:
                err = self._error
                self.disconnect()
                raise TimeoutError(
                    f"No leader actions on '{action_key(cfg.key_prefix)}' within {cfg.wait_for_leader_s:.0f} s. "
                    "Is ur3e-leader-publisher running and connecting to this machine (IP, port, key_prefix, "
                    "firewall)?"
                ) from err
            time.sleep(0.02)
        self._t_stats = time.monotonic()
        logger.info(f"{self} connected: receiving {len(self._keys)} action keys.")

    @check_if_not_connected
    def disconnect(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=1.0)
            self._thread = None
        self._transport.close()
        self._transport = None
        logger.info(f"{self} disconnected.")

    # ------------------------------------------------------------------ I/O
    @check_if_not_connected
    def get_action(self) -> dict[str, float]:
        if self._error is not None:
            raise RuntimeError(f"remote_teleop receiver stopped: {self._error}") from self._error
        now = time.monotonic()
        with self._lock:
            action = dict(self._latest)
            age = now - self._t_rx
        cfg = self.config

        if age > cfg.stale_after_s and not self._stale:
            self._stale = True
            why = "leader process gone" if not self._leader_alive else "no fresh packets"
            logger.warning(f"Leader link stale ({why}, {age * 1000:.0f} ms): holding the last command.")
        elif age <= cfg.stale_after_s and self._stale:
            self._stale = False
            logger.info("Leader link recovered.")
        if cfg.abort_after_s is not None and age > cfg.abort_after_s:
            raise RuntimeError(f"No leader action for {age:.1f} s (> abort_after_s={cfg.abort_after_s}).")

        if cfg.stats_period_s and now - self._t_stats > cfg.stats_period_s:
            self._log_stats(now)
        return action

    def send_feedback(self, feedback: dict[str, float]) -> None:
        raise NotImplementedError

    # ------------------------------------------------------------------ internals
    def _rx_loop(self) -> None:
        try:
            while not self._stop.is_set():
                self._drain_presence()
                try:
                    payload = self._actions.get(timeout=0.05)
                except Empty:
                    continue
                t_rx = time.monotonic()
                try:
                    seq, t_send, action = decode_action(payload)
                except MalformedMessage as e:  # counted, never fatal
                    self.stats["rejected"] += 1
                    logger.debug(f"Rejected leader packet: {e}")
                    continue
                if self._keys is None:
                    self._keys = frozenset(action)
                elif frozenset(action) != self._keys:
                    self.stats["rejected"] += 1
                    continue
                if seq <= self._seq:
                    # Reordered or duplicate. A publisher restart resets seq to 0: accept it after a quiet gap.
                    if t_rx - self._t_rx < 1.0:
                        self.stats["out_of_order"] += 1
                        continue
                    logger.info("Leader sequence restarted (publisher restart?).")
                with self._lock:
                    if self._latest is not None:
                        self.stats["max_gap_s"] = max(self.stats["max_gap_s"], t_rx - self._t_rx)
                    self._latest, self._seq, self._t_rx = action, seq, t_rx
                self.stats["received"] += 1
                self.stats["latency_s"] = time.time() - t_send
        except BaseException as e:  # surfaced on the next get_action
            logger.exception("remote_teleop receiver stopped")
            self._error = e

    def _drain_presence(self) -> None:
        while True:
            try:
                ev = self._presence.get(timeout=0)
            except Empty:
                return
            if ev.alive != self._leader_alive:
                self._leader_alive = ev.alive
                logger.info(f"Leader publisher {'present' if ev.alive else 'GONE'} ({ev.key}).")

    def _log_stats(self, now: float) -> None:
        dt = now - self._t_stats
        s = self.stats
        lat = f"{s['latency_s'] * 1000:.0f} ms (needs NTP-synced clocks)" if s["latency_s"] is not None else "n/a"
        logger.info(
            f"Leader link: {s['received'] / dt:.1f} msg/s, max gap {s['max_gap_s'] * 1000:.0f} ms, "
            f"out-of-order {s['out_of_order']}, rejected {s['rejected']}, "
            f"queue drops {self._actions.dropped}, one-way latency {lat}"
        )
        s.update(received=0, max_gap_s=0.0)
        self._t_stats = now