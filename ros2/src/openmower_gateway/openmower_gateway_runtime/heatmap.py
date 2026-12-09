"""Local heatmaps with the deployed 20 cm sensor-cell resolution."""

import math
import struct
from collections import OrderedDict

from sensor_msgs.msg import PointCloud2, PointField

from .wire import RpcError

RESOLUTION = 0.2
MAX_CELLS = 4096
MEASUREMENTS = ('om_v_battery', 'om_charge_current', 'om_mow_motor_rpm',
                'om_gps_accuracy', 'battery_percentage')


class Heatmaps:
    def __init__(self, gateway, sensors, qos):
        self.gateway = gateway
        identifiers = tuple(dict.fromkeys(name.strip() for name in sensors.split(',') if name.strip()))
        if any(identifier not in MEASUREMENTS for identifier in identifiers):
            raise ValueError('Heatmap sensor must name an installed numeric MQTT sensor')
        self.publishers = {name: gateway.create_publisher(PointCloud2, 'heatmap/' + name, qos)
                           for name in identifiers}
        self.cells = {name: OrderedDict() for name in identifiers}
        self.changed = set()
        self.bounds = None
        self.revision = ''

    def set_map(self, document, revision):
        if not self.publishers or self.revision == revision:
            return
        self.revision = revision
        points = ([point for area in document['areas'] for point in area['outline']]
                  if document is not None else [])
        if points:
            xs = [point['x'] for point in points]
            ys = [point['y'] for point in points]
            self.bounds = (min(xs), min(ys), max(xs), max(ys))
        else:
            self.bounds = None
        for series in self.cells.values():
            series.clear()
        self.changed.update(self.cells)

    def update(self, sensor, x, y, value):
        if sensor not in self.cells or self.bounds is None or not all(math.isfinite(v) for v in (x, y, value)):
            return
        min_x, min_y, max_x, max_y = self.bounds
        if not (min_x <= x <= max_x and min_y <= y <= max_y):
            return
        cell = (math.floor((x - min_x) / RESOLUTION), math.floor((y - min_y) / RESOLUTION))
        series = self.cells[sensor]
        if series.get(cell) != value:
            series[cell] = value
            self.changed.add(sensor)
        series.move_to_end(cell)
        if len(series) > MAX_CELLS:
            series.popitem(last=False)

    def points(self, name):
        if self.bounds is None:
            return []
        min_x, min_y, max_x, max_y = self.bounds
        return [(min(max_x, min_x + (cell_x + 0.5) * RESOLUTION),
                 min(max_y, min_y + (cell_y + 0.5) * RESOLUTION), 0.0, value)
                for (cell_x, cell_y), value in self.cells[name].items()]

    def publish(self):
        for name in self.changed:
            points = self.points(name)
            cloud = PointCloud2(height=1, width=len(points), is_dense=True, point_step=16,
                                row_step=16 * len(points))
            cloud.header.frame_id = 'map'
            cloud.header.stamp = self.gateway.get_clock().now().to_msg()
            for index, field in enumerate(('x', 'y', 'z', 'intensity')):
                cloud.fields.append(PointField(name=field, offset=index * 4, datatype=PointField.FLOAT32, count=1))
            cloud.data = b''.join(struct.pack('<ffff', *point) for point in points)
            self.publishers[name].publish(cloud)
        self.changed.clear()

    def get(self, params, packet, _request_id):
        if not packet.source.local:
            raise RpcError(-32601, 'Method "heatmap.get" not found')
        sensor = params.get('sensor_id') if isinstance(params, dict) else None
        if not isinstance(sensor, str) or sensor not in self.cells:
            raise RpcError(-32602, 'Select an installed heatmap sensor ID')
        return {'frame': 'map', 'sensor_id': sensor, 'resolution': RESOLUTION,
                'map_revision': self.revision, 'points': self.points(sensor)}
