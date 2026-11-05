"""Jelly column owned only by the managed base adapter. Positive held jog only."""
import math
from types import SimpleNamespace


class CenterLift:
    MAX_JOG_SPEED = 650  # SDK full-speed range, encoder counts/s

    def __init__(self, simulation=False):
        self.simulation = simulation
        self.board = None
        self.jog_speed = self.MAX_JOG_SPEED
        self.unavailable = "Lift feedback unavailable"
        self.fake = SimpleNamespace(height_percent=75., homed=True, moving=False, jog=False, at_upper=False,
                                    stall_fault=False, driver_fault_mask=0, vm_present=True,
                                    flash_interlock=False, fw_trial=False, fw_updating=False,
                                    homing=False, pos_move=False) if simulation else None

    async def open(self):
        if self.simulation:
            return
        try:
            from almond_axol.robot import JellyConfig
            from almond_axol.robot.lift import Lift
            from almond_axol.settings import shared_config
            config = shared_config(JellyConfig, "teleop", "jelly")
            if not config.lift:
                self.unavailable = "Lift disabled in robot settings"
                return
            from almond_axol.robot.lift import resolve_lift_channel
            from almond_axol.cli.can.setup import iface_up
            if type(config.lift_speed) is not int or not 0 < config.lift_speed <= self.MAX_JOG_SPEED:
                self.unavailable = "Configured lift speed must be between 1 and 650 counts/s"
                return
            self.jog_speed = config.lift_speed
            channel = resolve_lift_channel(config.lift_channel)
            if not iface_up(channel):
                self.unavailable = "Configured lift bus is down"
                return
            board = Lift(channel, jog_speed=self.jog_speed)
            await board.start()
            self.board = board
        except Exception as error:
            self.unavailable = f"Lift unavailable: {error}"

    @property
    def maximum_hold_seconds(self):
        return 3.  # allow the SDK's two-second startup window before the bounded stop

    def reading(self):
        if self.fake:
            return self.fake
        return self.board.status if self.board and self.board.status_is_fresh(.45) else None

    def issue(self, status):
        if status is None:
            return self.unavailable if self.board is None else "Lift feedback stale"
        if (not status.homed or status.height_percent is None
                or not math.isfinite(status.height_percent) or not 0 <= status.height_percent <= 100):
            return "Calibrated lift height unavailable"
        if (status.stall_fault or status.driver_fault_mask != 0 or status.vm_present is not True
                or status.flash_interlock or status.fw_trial or status.fw_updating or status.homing or status.pos_move):
            return "Lift board is busy, unpowered or reports a fault"
        if status.at_upper or status.height_percent >= 100:
            return "Lift at upper limit"
        return None

    def raise_held(self):
        if self.fake:
            self.fake.jog = self.fake.moving = True
            self.fake.velocity = self.jog_speed
        else:
            self.board.command(1)

    def stop(self):
        if self.fake:
            self.fake.jog = self.fake.moving = False
            self.fake.velocity = 0
        elif self.board:
            self.board.suspend()

    async def close(self):
        if self.board:
            await self.board.close()
