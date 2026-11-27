import logging
import time
from dataclasses import dataclass, field

from lerobot.configs import parser
from lerobot.teleoperators import (
    TeleoperatorConfig,
    make_teleoperator_from_config,
    omx_leader,
    so_leader,
)
from lerobot.transport.zenoh import ZenohConfig, ZenohTransport
from lerobot.utils.import_utils import register_third_party_plugins
from lerobot.utils.utils import init_logging

from . import config_bi_omx_leader_ur, config_omx_leader_ur  
from .wire import action_key, encode_action, presence_key

logger = logging.getLogger(__name__)


@dataclass
class LeaderPublisherConfig:
    teleop: TeleoperatorConfig
    # Zenoh locators of the robot machine, e.g. ["udp/192.168.1.50:7447"] (direct), or of a router with
    # mode=client, e.g. ["tcp/my-server.example.org:7447"].
    connect_endpoints: list[str] = field(default_factory=list)
    mode: str = "peer"
    zenoh_config_file: str | None = None
    key_prefix: str = "ur3e_teleop"  # must match --teleop.key_prefix on the robot side
    fps: float = 60.0  # publish rate; higher than the robot loop so it always has a fresh action
    wait_for_robot_s: float = 30.0  # wait for the robot side to subscribe before streaming
    stats_period_s: float = 10.0


@parser.wrap()
def publish(cfg: LeaderPublisherConfig) -> None:
    init_logging()
    if not cfg.connect_endpoints:
        raise ValueError("Set --connect_endpoints='[udp/<ROBOT_PC_IP>:7447]'")
    teleop = make_teleoperator_from_config(cfg.teleop)
    transport = ZenohTransport(
        ZenohConfig(
            mode=cfg.mode,
            connect_endpoints=cfg.connect_endpoints,
            config_file=cfg.zenoh_config_file,
            max_payload_bytes=64 * 1024,
        )
    )
    key = action_key(cfg.key_prefix)
    token = None
    teleop.connect()
    try:
        transport.open()
        token = transport.declare_token(presence_key(cfg.key_prefix))
        logger.info(
            f"Waiting up to {cfg.wait_for_robot_s:.0f} s for the robot side to subscribe to '{key}' ..."
        )
        transport.wait_for_subscriber(key, cfg.wait_for_robot_s)
        logger.info(f"Robot side found: streaming {teleop} at {cfg.fps:g} Hz. Ctrl-C to stop.")

        period = 1.0 / cfg.fps
        seq, sent, worst = 0, 0, 0.0
        t_stats = t_next = time.monotonic()
        while True:
            t0 = time.monotonic()
            transport.publish(key, encode_action(seq, teleop.get_action()))
            seq += 1
            sent += 1
            worst = max(worst, time.monotonic() - t0)
            if cfg.stats_period_s and t0 - t_stats > cfg.stats_period_s:
                logger.info(
                    f"Published {sent / (t0 - t_stats):.1f} msg/s, slowest tick {worst * 1000:.1f} ms"
                )
                t_stats, sent, worst = t0, 0, 0.0
            t_next += period
            delay = t_next - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            else:
                t_next = time.monotonic()  # overrun: don't try to catch up with a burst
    except KeyboardInterrupt:
        pass
    finally:
        try:
            if token is not None:
                token.undeclare()  # tells the robot side immediately that the leader is gone
        finally:
            transport.close()
            teleop.disconnect()


def main() -> None:
    register_third_party_plugins()
    publish()


if __name__ == "__main__":
    main()