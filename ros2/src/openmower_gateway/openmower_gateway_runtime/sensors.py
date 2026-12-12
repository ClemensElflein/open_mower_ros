"""ROS observations and metadata for the deployed MQTT sensor contract."""

import math
import re

from .wire import decode

#: Built-in sensor IDs mapped to display name, unit and measurement category.
STOCK = {
    'om_v_charge': ('V Charge', 'V', 'VOLTAGE'),
    'om_v_battery': ('V Battery', 'V', 'VOLTAGE'),
    'om_charge_current': ('Charge Current', 'A', 'CURRENT'),
    'om_charge_state': ('Charge State', '', 'UNKNOWN'),
    'om_left_esc_temp': ('Left ESC Temp', 'deg.C', 'TEMPERATURE'),
    'om_right_esc_temp': ('Right ESC Temp', 'deg.C', 'TEMPERATURE'),
    'om_mow_esc_temp': ('Mow ESC Temp', 'deg.C', 'TEMPERATURE'),
    'om_mow_motor_temp': ('Mow Motor Temp', 'deg.C', 'TEMPERATURE'),
    'om_mow_motor_current': ('Mow Motor Current', 'A', 'CURRENT'),
    'om_mow_motor_rpm': ('Mow Motor Revolutions', 'rpm', 'REVOLUTIONS'),
    'om_gps_accuracy': ('GPS Accuracy', 'm', 'UNKNOWN'),
    'battery_percentage': ('Battery', '%', 'PERCENT'),
}
#: Numeric range and alarm fields accepted from stock and custom sensors.
LIMITS = ('min_value', 'max_value', 'lower_critical_value', 'upper_critical_value')
#: Measurement categories understood by the MQTT application.
DESCRIPTIONS = {'UNKNOWN', 'TEMPERATURE', 'VELOCITY', 'ACCELERATION', 'VOLTAGE',
                'CURRENT', 'PERCENT', 'REVOLUTIONS'}
#: Maximum number of custom sensor entries retained at one time.
MAX_CUSTOM = 128


def valid_id(name):
    """Check that a sensor identifier fits a single bounded MQTT topic component."""
    return re.fullmatch(r'[A-Za-z_][A-Za-z0-9_]{0,63}', name) is not None


def finite_number(value):
    """Require a numeric reading within the supported magnitude, excluding booleans."""
    return type(value) in (float, int) and abs(value) <= 1e30


def blade_rpm(hardware, telemetry):
    """Prefer online ESC telemetry and fall back to valid hardware blade feedback."""
    if hardware and hardware.online:
        if telemetry and finite_number(telemetry.mower_esc.rpm):
            return telemetry.mower_esc.rpm
        if hardware.blade_feedback_valid and finite_number(hardware.blade_rpm):
            return hardware.blade_rpm
    return None


def measured_accuracy(localization):
    """Return position uncertainty in metres only for a valid position estimate."""
    if localization and localization.position_valid and 0 <= localization.position_accuracy < math.inf:
        return localization.position_accuracy
    return None


def metadata(sensor_id, name, unit, description, kind, limits):
    """Build a sensor description with explicit availability flags for numeric limits."""
    limits = {key: float(value) for key, value in limits.items() if key in LIMITS and finite_number(value)}
    return {'sensor_id': sensor_id, 'sensor_name': name, 'value_type': kind, 'value_description': description,
            'unit': unit, 'has_min_max': limits.get('min_value', 0) < limits.get('max_value', 0),
            'has_critical_low': 'lower_critical_value' in limits,
            'has_critical_high': 'upper_critical_value' in limits,
            **{key: limits.get(key, 0.0) for key in LIMITS}}


class Sensors:
    """Merge built-in and custom readings into the gateway's MQTT sensor catalogue."""

    def __init__(self, gateway, limits):
        """Apply configured limits to stock metadata and start with no custom samples."""
        self.gateway = gateway
        configured = decode(limits)
        self.stock = {key: metadata(key, *entry, 'STRING' if key == 'om_charge_state' else 'DOUBLE',
                                    configured.get(key, {})) for key, entry in STOCK.items()}
        self.custom = {}
        self.available = set()
        self.sampled = {}

    def receive(self, msg):
        """Validate and cache a timestamped custom reading without replacing stock IDs."""
        name = msg.sensor_id
        if (not valid_id(name) or name in self.stock or not 1 <= len(msg.sensor_name) <= 128
                or len(msg.unit) > 24 or msg.value_type not in (msg.STRING, msg.DOUBLE)):
            return
        value = msg.numeric_value if msg.value_type == msg.DOUBLE else msg.string_value
        if not (finite_number(value) or isinstance(value, str) and len(value) <= 512):
            return
        received = self.gateway.received_stamp(msg)
        if received is None:
            return
        if name not in self.custom and len(self.custom) >= MAX_CUSTOM:
            # Keep the catalogue bounded while allowing unused publishers to leave.
            self.expire(received, remove=True)
            if len(self.custom) >= MAX_CUSTOM:
                return
        limits = {}
        if msg.has_min_max:
            limits.update(min_value=msg.min_value, max_value=msg.max_value)
        if msg.has_critical_low:
            limits['lower_critical_value'] = msg.lower_critical_value
        if msg.has_critical_high:
            limits['upper_critical_value'] = msg.upper_critical_value
        info = metadata(name, msg.sensor_name, msg.unit,
                        msg.value_description if msg.value_description in DESCRIPTIONS else 'UNKNOWN',
                        'DOUBLE' if msg.value_type == msg.DOUBLE else 'STRING', limits)
        self.custom[name] = (msg, received, info, value)

    def expire(self, now, remove=False):
        """Return fresh custom samples and optionally evict stale entries and sample stamps."""
        fresh = {}
        for name, (msg, received, _info, value) in tuple(self.custom.items()):
            if self.gateway.is_fresh(msg, received, now):
                fresh[name] = (msg, value)
            elif remove:
                del self.custom[name]
                self.sampled.pop(name, None)
        return fresh

    def report(self, now, hardware, telemetry, battery, localization, pose, rpm):
        """Publish metadata, availability and current values and update spatial readings."""
        readings = {}
        if hardware and hardware.online:
            if battery:
                readings.update(om_v_battery=battery.voltage, om_charge_current=battery.current)
                if 0 <= battery.percentage <= 1:
                    readings['battery_percentage'] = battery.percentage * 100
            if rpm is not None:
                readings['om_mow_motor_rpm'] = rpm
            readings['om_charge_state'] = 'Charging' if hardware.charging else 'Not charging'
            if telemetry:
                charger = telemetry.charger
                charge_voltage = (charger.charge_voltage if math.isfinite(charger.charge_voltage)
                                  else charger.charge_voltage_adc)
                readings.update(om_v_charge=charge_voltage, om_left_esc_temp=telemetry.left_esc.temperature_pcb,
                                om_right_esc_temp=telemetry.right_esc.temperature_pcb,
                                om_mow_esc_temp=telemetry.mower_esc.temperature_pcb,
                                om_mow_motor_temp=telemetry.mower_esc.temperature_motor,
                                om_mow_motor_current=telemetry.mower_esc.current)
                if charger.available and math.isfinite(charger.charge_current):
                    readings['om_charge_current'] = charger.charge_current
                if charger.available and charger.status:
                    readings['om_charge_state'] = charger.status
        accuracy = measured_accuracy(localization)
        if accuracy is not None:
            readings['om_gps_accuracy'] = accuracy
        catalogue = {**self.stock, **{name: sample[2] for name, sample in self.custom.items()}}
        custom = self.expire(now)
        available = {name for name, value in readings.items() if isinstance(value, str) or finite_number(value)}
        available.update(custom)
        infos = [{**entry, 'available': name in available} for name, entry in catalogue.items()]
        self.gateway.publish_json('sensor_infos/json', infos, retained=True)
        for name in catalogue.keys() | self.available:
            self.gateway.publish(f'sensors/{name}/availability', 'online' if name in available else 'offline',
                                 retained=True)
        self.available = available
        for name in available:
            msg, value = custom[name] if name in custom else (None, readings[name])
            self.gateway.publish(f'sensors/{name}/data', str(value))
            if pose and finite_number(value):
                if msg is not None:
                    stamp = self.gateway.stamp_ns(msg)
                    if self.sampled.get(name) == stamp:
                        continue
                    self.sampled[name] = stamp
                self.gateway.heatmaps.update(name, pose['x'], pose['y'], value)
        self.gateway.heatmaps.publish()
