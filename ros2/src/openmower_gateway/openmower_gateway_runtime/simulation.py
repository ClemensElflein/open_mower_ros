"""App-compatible controls for the ROS 2 simulator and guarded manual input."""

import math
import time

from openmower_interfaces.srv import DisplaceSimulation, SetSimulationVoltage
from std_msgs.msg import Bool
from std_srvs.srv import SetBool, Trigger

from .wire import RpcError

CONTROLS = {
    'sim.emergency.set': ('stop', 'active', False),
    'sim.movement.set': ('stuck', 'allowed', True),
    'sim.battery.set': ('low_battery', 'full', True),
    'sim.gps.set': ('gps_good', 'good', False),
}
TWIST = 'sim.twist.set'
JOY = 'sim.joy_override.set'
EMERGENCY_LATCH = 1
EMERGENCY_STOP = 4


def number(params, key, low, high, default=None):
    value = params.get(key, default)
    if type(value) not in (int, float) or not low <= value <= high:
        raise RpcError(-32602, f'Simulator requires {key} between {low} and {high}')
    return float(value)


def boolean(params, key, default=None):
    value = params.get(key, default)
    if type(value) is not bool:
        raise RpcError(-32602, f'Simulator requires a boolean {key} value')
    return value


class Simulation:
    def __init__(self, gateway, latched):
        self.gateway = gateway
        self.clients = {name: gateway.create_client(SetBool, 'simulation/' + service)
                        for name, (service, _, _) in CONTROLS.items()}
        self.clients.update({
            'sim.dock.move': gateway.create_client(Trigger, 'simulation/move_to_dock'),
            'sim.displace': gateway.create_client(DisplaceSimulation, 'simulation/displace'),
        })
        self.voltage = gateway.create_client(SetSimulationVoltage, 'simulation/set_battery_voltage')
        self.methods = (*self.clients, TWIST, JOY)
        self.movement_allowed = None
        self.pending = None
        self.movement = gateway.create_subscription(Bool, 'simulation/movement_allowed',
                                                    self.receive_movement, latched)

    def receive_movement(self, message):
        self.movement_allowed = message.data

    def state(self):
        now = time.monotonic()
        hw = self.gateway.fresh(self.gateway.hardware, now)
        battery = self.gateway.fresh(self.gateway.battery, now)
        location = self.gateway.fresh(self.gateway.location, now)
        if hw is None or battery is None or not hw.online or self.movement_allowed is None:
            raise RpcError(-32001, 'Simulator observations are unavailable')
        if not math.isfinite(battery.voltage) or not math.isfinite(battery.percentage):
            raise RpcError(-32001, 'Simulator battery observations are unavailable')
        telemetry = self.gateway.fresh(self.gateway.telemetry, now)
        emergency_mask = telemetry.emergency_reason_mask if telemetry and telemetry.emergency_reason_valid else 0
        if hw.emergency_latched:
            emergency_mask |= EMERGENCY_LATCH
        linear, angular = self.gateway.sim_twist or (0.0, 0.0)
        available = [name for name, client in self.clients.items() if client.service_is_ready()]
        if self.gateway.manual_permitted(now):
            available.append(TWIST)
        return {
            'emergency_active': hw.emergency_active, 'emergency_latch': hw.emergency_latched,
            'emergency_reason': emergency_mask,
            'movement_allowed': self.movement_allowed, 'gps_good': bool(location and location.position_valid),
            'battery_volts': battery.voltage, 'battery_voltage': battery.voltage,
            'battery_percentage': max(0.0, min(1.0, battery.percentage)),
            'charging': hw.charging, 'twist_override': self.gateway.sim_twist is not None,
            'override_linear': linear, 'override_angular': angular, 'joy_override': False,
            'available_methods': sorted(available),
        }

    def report(self):
        try:
            self.gateway.publish_json('sim/state/json', self.state(), retained=True)
        except RpcError:
            self.gateway.publish('sim/state/json', b'', retained=True)

    def get(self, *_args):
        return self.state()

    def twist(self, params, packet):
        enabled = boolean(params, 'enabled', True)
        linear = number(params, 'linear', -1.0, 1.0, 0.0) if enabled else 0.0
        angular = number(params, 'angular', -2.0, 2.0, 0.0) if enabled else 0.0
        now = time.monotonic()
        if not self.gateway.manual_input(packet, now, linear, angular, simulation=True):
            raise RpcError(-32002, 'Simulator twist requires recording mode and a fresh neutral input',
                           {'reason_code': 'MANUAL_CONTROL_GUARDED'})
        self.report()
        return self.state()

    def change(self, name, params, packet, request_id):
        if name == 'sim.dock.move' and params == []:
            params = {}
        if not isinstance(params, dict):
            raise RpcError(-32602, 'Simulator requires named parameters')
        self.state()
        if name == TWIST:
            return self.twist(params, packet)
        if name == JOY:
            if boolean(params, 'enabled'):
                raise RpcError(-32002, 'Direct joystick override is unavailable. Use held controls in recording mode.',
                               {'reason_code': 'MANUAL_CONTROL_GUARDED'})
            return self.state()
        if self.pending is not None:
            raise RpcError(-32001, 'A simulator change is already in progress')
        client = self.clients[name]
        started = time.monotonic()
        ready = lambda state: True
        if name == 'sim.dock.move':
            request = Trigger.Request()
            ready = lambda state: state['charging'] or self.gateway.hardware.message.dock_contact
        elif name == 'sim.displace':
            request = DisplaceSimulation.Request(dx=number(params, 'dx', -100, 100, 0.0),
                                                dy=number(params, 'dy', -100, 100, 0.0),
                                                dheading=number(params, 'dheading', -math.tau, math.tau, 0.0))
        elif name == 'sim.battery.set' and ('volts' in params or 'voltage' in params):
            voltage = number(params, 'volts' if 'volts' in params else 'voltage', 0.0, 80.0)
            request = SetSimulationVoltage.Request(voltage=voltage)
            client = self.voltage
            ready = lambda state: abs(state['battery_volts'] - voltage) <= 0.12
        else:
            _, key, inverted = CONTROLS[name]
            value = boolean(params, key)
            request = SetBool.Request(data=(not value if inverted else value))
            if name == 'sim.movement.set':
                ready = lambda state: state['movement_allowed'] == value
            elif name == 'sim.emergency.set':
                ready = lambda state: (self.gateway.telemetry.received > started
                                       and bool(state['emergency_reason'] & EMERGENCY_STOP) == value)
            elif name == 'sim.gps.set':
                ready = lambda state: state['gps_good'] == value
            elif name == 'sim.battery.set':
                ready = lambda state: self.gateway.battery.received > started and (
                    state['battery_percentage'] >= 0.90 if value else state['battery_percentage'] <= 0.10)
        rpc = self.gateway.rpc
        self.pending = (None, None, packet, request_id)

        def done(reply, error):
            if error is None and not reply.success:
                error = RpcError(-32002, reply.message or 'Simulator rejected the command')
            if error is not None:
                self.pending = None
                rpc.reply(packet, request_id, error=error)
                return
            self.pending = (time.monotonic() + 2.0, ready, packet, request_id)

        rpc.call(client, request, done)

    def tick(self, now):
        if self.pending is None or self.pending[0] is None:
            return
        deadline, ready, packet, ident = self.pending
        try:
            state = self.state()
        except RpcError:
            state = None
        if state is not None and ready(state):
            self.pending = None
            self.gateway.rpc.reply(packet, ident, state)
            self.report()
        elif now >= deadline:
            self.pending = None
            self.gateway.rpc.reply(packet, ident, error=RpcError(-32001, 'Simulator change has not been observed'))
