"""App-compatible views of the ROS 2 simulator's typed fault controls."""

import math
import time

from std_srvs.srv import SetBool

from .wire import RpcError

CONTROLS = {
    'sim.emergency.set': ('stop', 'active', False),
    'sim.movement.set': ('stuck', 'allowed', True),
    'sim.battery.set': ('low_battery', 'full', True),
    'sim.gps.set': ('gps_good', 'good', False),
}
LEGACY_EMERGENCY_BITS = {
    'HARDWARE_ESTOP': 1, 'LIFTED': 2, 'BUMP': 4,
}


class Simulation:
    def __init__(self, gateway):
        self.gateway = gateway
        self.clients = {name: gateway.create_client(SetBool, 'simulation/' + service)
                        for name, (service, _, _) in CONTROLS.items()}
        self.movement_allowed = True

    def state(self):
        now = time.monotonic()
        hw = self.gateway.fresh(self.gateway.hardware, now)
        battery = self.gateway.fresh(self.gateway.battery, now)
        location = self.gateway.fresh(self.gateway.location, now)
        if hw is None or battery is None or not hw.online:
            raise RpcError(-32001, 'Simulator observations are unavailable')
        if not math.isfinite(battery.voltage) or not math.isfinite(battery.percentage):
            raise RpcError(-32001, 'Simulator battery observations are unavailable')
        return {
            'emergency_active': hw.emergency_active, 'emergency_latch': hw.emergency_latched,
            'emergency_reason': LEGACY_EMERGENCY_BITS.get(hw.emergency_reason, 0),
            'movement_allowed': self.movement_allowed, 'gps_good': bool(location and location.position_valid),
            'battery_volts': battery.voltage, 'battery_percentage': max(0.0, min(1.0, battery.percentage)),
            'charging': hw.charging, 'twist_override': False, 'override_linear': 0.0,
            'override_angular': 0.0, 'available_methods': sorted(self.clients),
        }

    def report(self):
        try:
            self.gateway.publish_json('sim/state/json', self.state(), retained=True)
        except RpcError:
            self.gateway.publish('sim/state/json', b'', retained=True)

    def get(self, *_args):
        return self.state()

    def change(self, name, params, packet, request_id):
        _, key, inverted = CONTROLS[name]
        if not isinstance(params, dict) or type(params.get(key)) is not bool:
            raise RpcError(-32602, f'Simulator requires a boolean {key} value')
        value = params[key]

        def done(reply, error):
            gateway = self.gateway
            if error is None and not reply.success:
                error = RpcError(-32002, reply.message or 'Simulator rejected the command')
            if error is not None:
                gateway.rpc.reply(packet, request_id, error=error)
                return
            if name == 'sim.movement.set':
                self.movement_allowed = value
            try:
                state = self.state()
            except RpcError as state_error:
                gateway.rpc.reply(packet, request_id, error=state_error)
            else:
                gateway.rpc.reply(packet, request_id, state)

        self.state()
        self.gateway.rpc.call(self.clients[name], SetBool.Request(data=(not value if inverted else value)), done)
