"""MQTT broker I/O. ROS callbacks consume a bounded ingress queue."""

import time
import uuid
from dataclasses import dataclass

import paho.mqtt.client as mqtt
from paho.mqtt.packettypes import PacketTypes
from paho.mqtt.properties import Properties
from paho.mqtt.subscribeoptions import SubscribeOptions

from .wire import MAX_PACKET, TELEOP_MAX_PACKET


@dataclass(frozen=True)
class Packet:
    """MQTT input with connection generation, monotonic receipt time and delivery flags."""

    source: object
    generation: int
    topic: str
    payload: bytes
    received: float
    retained: bool = False
    duplicate: bool = False


class Broker:
    """Connect one MQTT endpoint to the gateway's inbound queue and publication topics."""

    def __init__(self, host, port, prefix, ingress, *, local, username='', password='', tls=False,
                 read_only=False, owner_enabled=False):
        """Prepare a local or remote broker client and configure asynchronous connection."""
        if not host or not 1 <= port <= 65535 or any(value in prefix for value in ('\x00', '#', '+')):
            raise ValueError('Invalid MQTT host, port or topic prefix')
        self.prefix = prefix + '/' if prefix and not prefix.endswith('/') else prefix
        self.local = local
        self.read_only = read_only
        self.owner_enabled = local and owner_enabled and not read_only
        self.connection_issue = "MQTT_DISCONNECTED"
        self.ingress = ingress
        self.generation = 0
        self.connected = False
        self.large_reply = None
        self.topics = {self.prefix + topic: topic for topic in (
            'action', 'teleop', 'rpc/request',
        )}
        if self.owner_enabled:
            self.topics[self.prefix + 'owner/rpc/request'] = 'owner/rpc/request'
        self.client = mqtt.Client(
            mqtt.CallbackAPIVersion.VERSION2, client_id=f'openmower-{uuid.uuid4().hex[:16]}',
            protocol=mqtt.MQTTv311 if read_only else mqtt.MQTTv5,
            clean_session=True if read_only else None,
        )
        if username:
            self.client.username_pw_set(username, password)
        if tls:
            self.client.tls_set()
        self.client.will_set(self.prefix + 'availability', 'offline', qos=1, retain=True)
        self.client.reconnect_delay_set(min_delay=1, max_delay=15)
        self.client.max_queued_messages_set(32)
        self.client.on_connect = self._connect
        self.client.on_connect_fail = self._connect_fail
        self.client.on_disconnect = self._disconnect
        self.client.on_message = self._message
        options = {}
        if not read_only:
            properties = Properties(PacketTypes.CONNECT)
            properties.MaximumPacketSize = MAX_PACKET + 4096
            options = {'clean_start': True, 'properties': properties}
        self.client.connect_async(host, port, keepalive=10, **options)

    def start(self):
        """Start the MQTT network thread after gateway initialization."""
        self.client.loop_start()

    def _connect(self, client, _userdata, _flags, reason_code, properties):
        """Check broker capabilities and subscribe according to the connection's permissions."""
        if reason_code.is_failure:
            self.connection_issue = 'MQTT_5_REQUIRED' if reason_code == 132 else 'MQTT_CONNECTION_REFUSED'
            return
        if getattr(properties, 'RetainAvailable', 1) == 0:
            self.connection_issue = 'MQTT_RETAIN_REQUIRED'
            client.disconnect()
            return
        self.connection_issue = ''
        self.generation += 1
        self.connected = True
        if self.read_only:
            client.subscribe(self.prefix + 'rpc/request', qos=0)
        else:
            options = SubscribeOptions(qos=0, retainAsPublished=True)
            client.subscribe([(topic, options) for topic in self.topics])

    def _connect_fail(self, *_args):
        """Record reachability failure while preserving a known protocol mismatch."""
        if self.connection_issue != 'MQTT_5_REQUIRED':
            self.connection_issue = 'MQTT_UNREACHABLE'

    def _disconnect(self, *_args):
        """Clear connection and pending publication state while retaining specific errors."""
        self.connected = False
        self.large_reply = None
        if not self.connection_issue:
            self.connection_issue = 'MQTT_DISCONNECTED'

    def _message(self, _client, _userdata, message):
        """Queue recognized packets within the size limit for their topic."""
        topic = self.topics.get(message.topic)
        if topic == 'teleop':
            limit = TELEOP_MAX_PACKET
        else:
            limit = MAX_PACKET if topic in ('rpc/request', 'owner/rpc/request') else 128
        if topic is not None and len(message.payload) <= limit:
            self.ingress(Packet(self, self.generation, topic, message.payload, time.monotonic(),
                                message.retain, message.dup))

    def valid(self, generation):
        """Check that a packet still belongs to the active MQTT connection."""
        return self.connected and generation == self.generation

    def publish(self, topic, payload, retained=False):
        """Queue a prefixed publication and use QoS 1 for retained data."""
        return self.connected and self.client.publish(
            self.prefix + topic, payload, qos=int(retained), retain=retained,
        ).rc == mqtt.MQTT_ERR_SUCCESS

    def can_publish_history(self):
        """Allow at most one large history response in flight on this connection."""
        pending = self.large_reply
        return pending is None or pending.is_published()

    def publish_history(self, topic, payload):
        """Queue a large response and track its completion for backpressure."""
        if not self.connected or not self.can_publish_history():
            return False
        pending = self.client.publish(self.prefix + topic, payload, qos=0)
        if pending.rc != mqtt.MQTT_ERR_SUCCESS:
            return False
        self.large_reply = pending
        return True

    def close(self):
        """Publish retained offline status when connected, then stop the network loop."""
        if self.connected:
            result = self.client.publish(self.prefix + 'availability', 'offline', qos=1, retain=True)
            try:
                result.wait_for_publish(timeout=0.25)
            except RuntimeError:
                pass
        self.client.disconnect()
        self.client.loop_stop()
