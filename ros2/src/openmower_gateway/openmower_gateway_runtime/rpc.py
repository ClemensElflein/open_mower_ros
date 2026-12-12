"""JSON-RPC routing, typed service calls and provider leases."""

import re
import sqlite3
import time
import uuid
from functools import partial
from dataclasses import dataclass

from openmower_gateway.msg import RpcRequest
from openmower_interfaces.srv import SaveMap

from .owner import OWNER_METHODS, PRIVATE_WRITES
from .simulation import TWIST
from .wire import MAX_HISTORY_RESPONSE, MAX_PACKET, RpcError, decode, encode, parse_rpc

#: Registration lifetime in seconds before a custom method provider must renew.
LEASE = 15
#: Monotonic time budget in seconds for each ROS service or provider response.
RPC_TIMEOUT = 5.0
#: Combined limit on outstanding ROS service calls and provider requests.
MAX_PENDING = 32
#: Permitted syntax and length for provider identifiers and RPC method names.
METHOD_NAME = re.compile(r'[A-Za-z0-9_][A-Za-z0-9_.-]{0,95}\Z')
#: Methods eligible for the larger history response budget and publication limit.
HISTORY_READS = {'events.history', 'position.history'}
#: Method prefixes unavailable for registration by external ROS providers.
RESERVED = ('meta.', 'ext.', 'mission.', 'map.', 'rpc.', 'diagnostics.', 'telemetry.', 'params.')


@dataclass
class Pending:
    """Track a response deadline and completion callback for one asynchronous call."""

    deadline: float
    done: object
    client: object = None
    provider: str = ''


class Rpc:
    """Route MQTT requests to gateway methods, ROS services and leased providers."""

    def __init__(self, gateway):
        """Register built-in handlers and expose optional capabilities from the gateway."""
        self.gateway = gateway
        self.pending = {}
        self.providers = {}
        self.methods = {
            'rpc.ping': self.ping, 'rpc.methods': self.list_methods,
            'mission.get_state': self.snapshot, 'mission.command': self.command,
            'map.get': self.map_get, 'map.replace': self.map_replace,
            'diagnostics.get': self.diagnostics, 'mowing.plan': gateway.preview.request,
            'events.history': self.events, 'events.history.list': self.dates,
            'events.history.delete': self.delete_events,
            'position.history': self.positions, 'position.history.list': self.jobs,
            'position.history.delete': self.delete_positions, 'logs.recent': self.logs,
        }
        if gateway.heatmaps.publishers:
            self.methods['heatmap.get'] = gateway.heatmaps.get
        self.owner_methods = {name: partial(gateway.owner.request, name) for name in OWNER_METHODS
                              if (gateway.owner.privacy if name.startswith('telemetry.') else gateway.owner.settings)}
        self.mutations = {'mission.command', 'map.replace', 'events.history.delete',
                          'position.history.delete'}
        if gateway.simulation is not None:
            self.methods['sim.state.get'] = gateway.simulation.get
            for name in gateway.simulation.methods:
                self.methods[name] = partial(gateway.simulation.change, name)
                self.mutations.add(name)

    def register(self, req, res):
        """Renew a provider's exclusive method lease or release it with an empty list."""
        expires = time.monotonic() + LEASE
        previous = self.providers.get(req.node_id)
        methods = set(req.methods)
        if (not METHOD_NAME.fullmatch(req.node_id) or len(methods) > 64
                or (previous is None and len(self.providers) >= 16)
                or any(not METHOD_NAME.fullmatch(method) or method in self.methods
                       or method.startswith(RESERVED) for method in methods)):
            res.reason = 'Invalid provider, methods, or registration limit'
            return res
        occupied = set().union(*(names for node_id, (names, _) in self.providers.items()
                                 if node_id != req.node_id))
        if methods & occupied:
            res.reason = 'Method already has a registered provider'
            return res
        if methods:
            self.providers[req.node_id] = (methods, expires)
        else:
            self.providers.pop(req.node_id, None)
        res.accepted = True
        res.lease_seconds = LEASE
        return res

    def expire(self, now):
        """Drop expired registrations and complete overdue calls with a timeout error."""
        for node_id, (_, expires) in list(self.providers.items()):
            if now >= expires:
                del self.providers[node_id]
        for key, pending in list(self.pending.items()):
            if now >= pending.deadline:
                del self.pending[key]
                if pending.client is not None:
                    pending.client.remove_pending_request(key)
                pending.done(None, RpcError(-32001, 'ROS request timed out'))

    def request(self, packet):
        """Validate the request and broker permissions before dispatching a method."""
        request_id = None
        try:
            request = parse_rpc(packet.payload)
            request_id = request['id']
            method = request.get('method')
            if request.get('jsonrpc') != '2.0' or not isinstance(method, str):
                raise RpcError(-32600, 'Invalid JSON-RPC version or method')
            if method.startswith(('meta.', 'ext.')):
                return
            params = request.get('params', {})
            if not isinstance(params, (dict, list)):
                raise RpcError(-32602, 'Params must be an object or array')
            private = packet.topic == 'owner/rpc/request'
            if private and not (packet.source.local and packet.source.owner_enabled):
                return
            if private and (packet.retained or packet.duplicate):
                raise RpcError(-32003, 'Retained or replayed owner requests are rejected')
            provider = None if private else self.provider(method)
            if private and method not in ('rpc.methods', 'rpc.ping'):
                handler = self.owner_methods.get(method)
            else:
                handler = self.methods.get(method)
            if handler is None and provider is None:
                raise RpcError(-32601, f'Method "{method[:96]}" not found')
            if method in self.mutations or method in PRIVATE_WRITES or provider is not None:
                if packet.source.read_only:
                    raise RpcError(-32002, 'Broker connection is read-only')
                if packet.retained or packet.duplicate:
                    raise RpcError(-32003, 'Retained or replayed commands are rejected')
                # Twist frames are ephemeral input with their own freshness and
                # deadman checks. A held stick must not consume durable replay storage.
                ephemeral_twist = method == TWIST and provider is None and self.gateway.simulation is not None
                if not ephemeral_twist and not self.gateway.history.reserve(request_id):
                    raise RpcError(-32003, 'Request ID was already used or replay storage is full')
            if provider is not None:
                self.forward(provider, method, params, packet, request_id)
            else:
                history = method in HISTORY_READS
                if history and not packet.source.can_publish_history():
                    raise RpcError(-32001, 'A large history response is still being published')
                result = handler(params, packet, request_id)
                if result is not None:
                    self.reply(packet, request_id, result, history=history)
        except RpcError as error:
            self.reply(packet, request_id, error=error)
        except (ValueError, KeyError, TypeError, RecursionError, OverflowError):
            self.reply(packet, request_id, error=RpcError(-32602, 'Invalid method parameter(s)'))
        except sqlite3.Error:
            self.reply(packet, request_id, error=RpcError(-32001, 'Local history or replay store unavailable'))

    @staticmethod
    def reply(packet, request_id, result=None, error=None, *, history=False):
        """Publish a bounded response only to the requesting broker connection generation."""
        if not packet.source.valid(packet.generation):
            return
        response = {'jsonrpc': '2.0', 'id': request_id}
        if error is not None:
            response['error'] = {'code': error.code, 'message': str(error)}
            if error.data is not None:
                response['error']['data'] = error.data
        else:
            response['result'] = result
        topic = 'owner/rpc/response' if packet.topic == 'owner/rpc/request' else 'rpc/response'
        try:
            payload = encode(response).encode()
            if len(payload) > (MAX_HISTORY_RESPONSE if history else MAX_PACKET):
                if history:
                    Rpc.reply(packet, request_id, error=RpcError(-32004, 'History exceeds the maximum MQTT response size',
                              {'reason_code': 'HISTORY_RESPONSE_TOO_LARGE'}))
                    return
                raise ValueError('Response too large')
        except (ValueError, OverflowError, RecursionError):
            payload = encode({'jsonrpc': '2.0', 'id': request_id,
                              'error': {'code': -32603, 'message': 'Invalid or oversized RPC response'}})
        if history and len(payload) > MAX_PACKET:
            if not packet.source.publish_history(topic, payload):
                Rpc.reply(packet, request_id, error=RpcError(-32001, 'Could not publish the history response'))
        else:
            packet.source.publish(topic, payload)

    def call(self, client, request, done):
        """Schedule a ROS service call and track its deadline without blocking MQTT work."""
        if not client.service_is_ready() or len(self.pending) >= MAX_PENDING:
            done(None, RpcError(-32001, 'ROS service unavailable or gateway is busy'))
            return
        try:
            future = client.call_async(request)
        except (RuntimeError, ValueError):
            done(None, RpcError(-32001, 'ROS service unavailable'))
            return
        self.pending[future] = Pending(time.monotonic() + RPC_TIMEOUT, done, client)

        def completed(finished):
            """Complete the pending call once, ignoring replies received after expiry."""
            pending = self.pending.pop(finished, None)
            if pending:
                try:
                    result = finished.result()
                except Exception:
                    pending.done(None, RpcError(-32603, 'ROS request failed'))
                else:
                    pending.done(result, None)

        future.add_done_callback(completed)

    def provider(self, method):
        """Return the registered node ID for a method or None if unclaimed."""
        return next((node_id for node_id, (methods, _) in self.providers.items()
                     if method in methods), None)

    def forward(self, provider, method, params, packet, request_id):
        """Assign an internal call ID and send a request to a registered ROS provider."""
        if len(self.pending) >= MAX_PENDING:
            raise RpcError(-32001, 'Gateway is busy')
        call_id = uuid.uuid4().hex
        msg = RpcRequest(node_id=provider, call_id=call_id, id=request_id, method=method,
                         params=encode(params))
        callback = lambda result, error: self.reply(packet, request_id, result, error)
        self.pending[call_id] = Pending(time.monotonic() + RPC_TIMEOUT, callback, provider=provider)
        self.gateway.provider_pub.publish(msg)

    def provider_response(self, msg):
        """Resolve a matching provider call after checking response size and JSON."""
        pending = self.pending.get(msg.call_id)
        if pending is None or pending.provider != msg.node_id:
            return
        del self.pending[msg.call_id]
        if msg.error_code:
            pending.done(None, RpcError(msg.error_code, msg.error_message[:512]))
            return
        try:
            if len(msg.result.encode()) > MAX_PACKET:
                raise ValueError('Oversized provider reply')
            result = decode(msg.result)
        except (ValueError, RecursionError):
            pending.done(None, RpcError(-32603, 'Invalid provider JSON response'))
        else:
            pending.done(result, None)

    @staticmethod
    def ping(*_args):
        """Confirm that the gateway can answer an RPC without calling ROS."""
        return 'pong'

    def list_methods(self, _params, packet, _request_id):
        """List methods visible to this broker and request channel."""
        names = set(self.methods)
        if packet.topic == 'owner/rpc/request':
            return sorted({'rpc.methods', 'rpc.ping', *self.owner_methods})
        if not packet.source.local:
            names.discard('heatmap.get')
            names.discard('logs.recent')
            names.discard('diagnostics.get')
        if packet.source.read_only:
            return sorted(names - self.mutations)
        return sorted(names.union(*(methods for methods, _ in self.providers.values())))

    def snapshot(self, _params, packet, _request_id):
        """Return the mission state retained for the requesting broker."""
        data = self.gateway.retained.get((packet.source, 'mission/state/json'))
        if not data:
            raise RpcError(-32001, 'Mission snapshot is unavailable')
        return decode(data)

    def diagnostics(self, _params, packet, _request_id):
        """Return the operator snapshot retained for this connection when available."""
        data = self.gateway.retained.get((packet.source, 'diagnostics/json'))
        if not data:
            raise RpcError(-32001, 'Operator diagnostics are unavailable')
        return decode(data)

    def command(self, params, packet, request_id):
        """Submit a validated mission command with an optional expected revision."""
        if not isinstance(params, dict):
            raise RpcError(-32602, 'Expected command, optional argument and expected_revision')
        command = params.get('command')
        argument = params.get('argument', '')
        revision = params.get('expected_revision')
        if (not isinstance(command, str) or not 1 <= len(command) <= 64
                or not isinstance(argument, str) or len(argument) > 256
                or (revision is not None and (type(revision) is not int or not 0 <= revision < 2**64))):
            raise RpcError(-32602, 'Invalid mission command or revision')

        def done(reply, error):
            """Report the accepted revision or include the mission's rejection reason."""
            if error is None and not reply.accepted:
                error = RpcError(-32002, reply.message or 'Mission rejected the command',
                                 {'reason_code': reply.reason_code, 'revision': reply.revision})
            result = None if error else {'accepted': True, 'revision': reply.revision,
                                         'reason_code': reply.reason_code, 'message': reply.message}
            self.reply(packet, request_id, result, error)

        self.gateway.mission_command(command, argument, 'mqtt:' + request_id, revision, done)

    def map_get(self, _params, _packet, _request_id):
        """Return the cached vector map and revision together."""
        if self.gateway.map_document is None:
            raise RpcError(-32001, 'Map service is unavailable')
        return {'map': self.gateway.map_document, 'revision': self.gateway.map_revision}

    def map_replace(self, params, packet, request_id):
        """Submit a revision-checked replacement while preserving unedited app extensions."""
        gateway = self.gateway
        if gateway.map_document is None or gateway.map_writing:
            raise RpcError(-32001, 'Map service is unavailable or saving a previous request')
        positional = isinstance(params, list)
        if positional:
            if len(params) != 1:
                raise RpcError(-32602, 'Missing map parameter')
            proposed = params[0]
            revision = gateway.map_revision
        else:
            proposed = params.get('map')
            revision = params.get('expected_revision', gateway.map_revision)
        if not isinstance(proposed, dict) or not isinstance(revision, str):
            raise RpcError(-32602, 'Expected map object and revision')
        if not all(isinstance(proposed.get(key), list) for key in ('areas', 'docking_stations')):
            raise RpcError(-32602, 'Expected area and docking station lists')
        if revision != gateway.map_revision:
            raise RpcError(-32002, 'Map changed; refresh the current revision before saving',
                           {'revision': gateway.map_revision})
        # The deployed app strips fields outside its editing schema. Preserve
        # map and record extensions for that client, including saved holes.
        if positional or 'expected_revision' not in params:
            previous = gateway.map_document
            proposed = {**previous, **proposed}
            for key in ('areas', 'docking_stations'):
                originals = {item['id']: item for item in previous[key]}
                proposed[key] = [merge_record(originals.get(item['id'], {}), item) for item in proposed[key]]
            if proposed.get('selected_dock_id') not in {dock['id'] for dock in proposed['docking_stations']}:
                proposed.pop('selected_dock_id', None)
        payload = encode(proposed)
        area_count = len(proposed['areas'])
        gateway.map_writing = True

        def done(reply, error):
            """Schedule a map refresh and reply using the caller's positional or named format."""
            gateway.map_writing = False
            gateway.map_refresh = 0
            if error is None and not reply.success:
                error = RpcError(-32002, reply.reason, {'revision': reply.revision})
            if error:
                self.reply(packet, request_id, error=error)
                return
            result = f'Successfully stored map ({area_count} areas)' if positional else {
                'revision': reply.revision, 'reason': reply.reason,
            }
            self.reply(packet, request_id, result)

        self.call(gateway.map_save, SaveMap.Request(expected_revision=revision, map_json=payload), done)

    @staticmethod
    def parameter(params, name):
        """Read one optional bounded string from named or positional parameters."""
        if isinstance(params, list):
            if len(params) > 1:
                raise RpcError(-32602, f'Expected at most one {name}')
            value = params[0] if params else None
        else:
            if params.keys() - {name}:
                raise RpcError(-32602, f'Invalid {name} parameters')
            value = params.get(name)
        if value is not None and (not isinstance(value, str) or len(value) > 128):
            raise RpcError(-32602, f'Invalid {name}')
        return value

    def events(self, params, *_args):
        """Return event history for a selected local date or today."""
        return self.gateway.history.events(self.parameter(params, 'date'))

    def dates(self, *_args):
        """List dates with available event history in descending order."""
        return self.gateway.history.dates()

    def delete_events(self, params, *_args):
        """Remove history for the selected date, or all event days when omitted."""
        return self.gateway.history.delete_events(self.parameter(params, 'date'))

    def positions(self, params, *_args):
        """Return the recorded track for a selected job or the latest one."""
        return self.gateway.history.track(self.parameter(params, 'job_id'))

    def jobs(self, *_args):
        """List jobs that have recorded positions."""
        return self.gateway.history.jobs()

    def delete_positions(self, params, *_args):
        """Remove selected or all stored tracks except those for active jobs."""
        mission = self.gateway.mission.message
        return self.gateway.history.delete_track(self.parameter(params, 'job_id'),
                                                 mission.job_id if mission else '')

    def logs(self, params, packet, _request_id):
        """Return recent local ROS logs filtered by time, severity and result count."""
        if not packet.source.local:
            raise RpcError(-32601, 'Method "logs.recent" not found')
        if not isinstance(params, dict):
            raise RpcError(-32602, 'Expected log filter object')
        levels = {'DEBUG': 10, 'INFO': 20, 'WARN': 30, 'ERROR': 40, 'FATAL': 50}
        since, limit, level = params.get('since', 0), params.get('limit', 200), params.get('level', 'WARN')
        if (type(since) not in (int, float) or type(limit) is not int or not 1 <= limit <= 500
                or level not in levels):
            raise RpcError(-32602, 'Invalid log filter')
        return [{**entry, 'level': next((name for name, value in levels.items()
                                        if value == entry['level']), 'UNKNOWN')}
                for entry in self.gateway.logs
                if entry['t'] > since and entry['level'] >= levels[level]][-limit:]


def merge_record(original, edited):
    """Overlay app edits while retaining unknown record fields and nested properties."""
    return {**original, **edited, 'properties': {
        **original.get('properties', {}), **edited.get('properties', {}),
    }}
