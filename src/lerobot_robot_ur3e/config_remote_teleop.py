from dataclasses import dataclass, field

from lerobot.teleoperators.config import TeleoperatorConfig

from .wire import DEFAULT_PORT

def _default_listen() -> list[str]:
    return [f"udp/0.0.0.0:{DEFAULT_PORT}"]

@TeleoperatorConfig.register_subclass("remote_teleop")
@dataclass
class RemoteTeleopConfig(TeleoperatorConfig):
    """Robot-side teleoperator: receives the actions an operator machine publishes with
    `ur3e-leader-publisher`. Use it in place of the physical leader:

        lerobot-teleoperate --robot.type=ur3e_follower ... --teleop.type=remote_teleop

    Endpoints are Zenoh locators. Direct (default): this machine listens, the operator connects to it.
    Through a router on a server: set mode=client and connect_endpoints=[tcp/<server>:7447], no listen.
    """

    mode: str = "peer"  # "peer" = direct, "client" = via a zenohd router
    listen_endpoints: list[str] = field(default_factory=_default_listen)
    connect_endpoints: list[str] = field(default_factory=list)
    zenoh_config_file: str | None = None  # optional JSON5 for TLS / auth; endpoints above still apply
    key_prefix: str = "ur3e_teleop"  # must match the publisher; use one per robot cell

    # connect() blocks until the first leader action arrives (so the robot never starts without one).
    wait_for_leader_s: float = 60.0
    # No fresh action for this long -> warn and keep returning the last action (the arm holds still).
    stale_after_s: float = 0.25
    # Optional: end the session if the link stays down this long (None = hold forever, wait for it).
    abort_after_s: float | None = None
    # Period of the link statistics log line (rate, gaps, drops). 0 disables it.
    stats_period_s: float = 10.0