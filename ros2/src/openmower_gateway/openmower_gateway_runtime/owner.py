"""Local configuration, live mission tuning and owner consent."""

import time
from concurrent.futures import ThreadPoolExecutor

from openmower_diagnostics.privacy import Privacy
from rcl_interfaces.srv import GetParameters, ListParameters, SetParametersAtomically
from rclpy.parameter import Parameter, parameter_value_to_python

from .settings import FIELDS, Settings
from .wire import RpcError

#: Settings and consent operations exposed through the owner channel.
OWNER_METHODS = frozenset({
    'params.get', 'params.preview', 'params.set', 'params.save', 'params.rollback',
    'telemetry.get', 'telemetry.preview', 'telemetry.set',
})
#: Owner operations that can alter live settings, local files or consent records.
PRIVATE_WRITES = frozenset({'params.set', 'params.save', 'params.rollback', 'telemetry.preview', 'telemetry.set'})


class OwnerConfig:
    """Coordinate local settings and consent work with asynchronous mission parameters."""

    def __init__(self, gateway, config_path, data_dir, map_path):
        """Open configured settings and create a single worker and mission service clients."""
        self.gateway = gateway
        self.settings = None
        self.privacy = Privacy(config_path, data_dir, map_path or None) if config_path else None
        self.worker = ThreadPoolExecutor(max_workers=1, thread_name_prefix='mower-settings')
        self.pending = None
        self.applying = False
        self.polling = False
        self.poll_after = 0.0
        self.live = None
        self.epoch = 0
        self.list_parameters = gateway.create_client(ListParameters, 'openmower_mission/list_parameters')
        self.get_parameters = gateway.create_client(GetParameters, 'openmower_mission/get_parameters')
        self.set_parameters = gateway.create_client(SetParametersAtomically,
                                                     'openmower_mission/set_parameters_atomically')
        if config_path:
            try:
                self.settings = Settings(config_path)
            except (OSError, ValueError, RecursionError):
                gateway.get_logger().warning('Application settings could not be loaded from installation YAML')

    def loaded(self, result):
        """Annotate saved settings with live values, overrides and field availability."""
        live_known = self.live is not None
        differences = ({name: value for name, value in self.live.items() if value != result['values'].get(name)}
                       if live_known else {})
        updates = {name: value for name, value in differences.items() if FIELDS[name].live}
        fields = result.get('fields')
        if fields is not None:
            fields = {name: (field if name in (self.live or {}) or field['apply_mode'] == 'restart' else {
                **field, 'live_editable': False, 'readOnly': True,
                'reason_code': field.get('reason_code', 'LIVE_SETTINGS_UNAVAILABLE'),
            }) for name, field in fields.items()}
            result = {**result, 'fields': fields}
        restart = bool(differences) if live_known else None
        return {**result, 'effective_values': self.live, 'session_overrides': updates,
                'requires_restart': restart}

    def describe_settings(self):
        """Return the combined settings view or None when no installation is loaded."""
        if self.settings is None:
            return None
        return self.loaded(self.settings.describe())

    def request(self, method, params, packet, request_id):
        """Queue one owner operation and reject overlapping edits or live applications."""
        if self.pending is not None or self.applying:
            raise RpcError(-32001, 'A settings operation is already in progress')
        self.pending = (self.worker.submit(self.execute, method, params), packet, request_id, method)

    def execute(self, method, params):
        """Run the selected settings or telemetry operation on the local worker."""
        if method.startswith('params.'):
            if self.settings is None:
                raise RpcError(-32001, 'Installation settings are unavailable')
            if method == 'params.get':
                return self.settings.describe()
            if method == 'params.set':
                return self.settings.session_edits(params)
            if method == 'params.save':
                return self.settings.save(params)
            if method == 'params.rollback':
                return self.settings.rollback(params)
            return self.settings.preview(params)
        if self.privacy is None:
            raise RpcError(-32001, 'Telemetry settings are unavailable')
        if method == 'telemetry.get':
            return self.privacy.describe()
        if not isinstance(params, dict) or set(params) - {'level', 'confirmation'}:
            raise ValueError('Expected a telemetry level and optional confirmation')
        level = params.get('level')
        if not isinstance(level, str):
            raise ValueError('Choose NONE, LOW or FULL')
        if method == 'telemetry.preview':
            return self.privacy.preview(level)
        confirmation = params.get('confirmation')
        if confirmation is not None and (not isinstance(confirmation, str) or len(confirmation) > 256):
            raise ValueError('Invalid telemetry confirmation')
        return self.privacy.set_level(level, confirmation)

    def tick(self):
        """Poll live parameters and complete pending requests on the gateway thread."""
        self.poll_live()
        if self.pending is None or not self.pending[0].done():
            return
        future, packet, request_id, method = self.pending
        self.pending = None
        respond = lambda result=None, error=None: self.gateway.rpc.reply(packet, request_id, result, error)
        try:
            result = future.result()
        except RpcError as error:
            respond(error=error)
        except (ValueError, RecursionError) as error:
            respond(error=RpcError(-32602, str(error)))
        except OSError:
            respond(error=RpcError(-32001, 'Local settings storage is unavailable'))
        else:
            if method in ('params.set', 'params.rollback'):
                if packet.source.valid(packet.generation):
                    self.apply_live(result, respond, method == 'params.rollback')
                return
            if method.startswith('params.'):
                result = self.loaded(result)
            if method in ('params.save', 'telemetry.set'):
                self.gateway.publish_parameters()
            respond(result)

    def poll_live(self):
        """Discover available mission fields before reading their values asynchronously."""
        now = time.monotonic()
        if (self.settings is None or self.polling or self.applying or now < self.poll_after):
            return
        self.poll_after = now + 1.0
        self.polling = True
        epoch = self.epoch

        def update(values):
            """Publish changed live values only if no intervening edit superseded the poll."""
            self.polling = False
            if epoch == self.epoch and self.live != values:
                self.live = values
                self.gateway.publish_parameters()

        def listed(reply, error):
            """Request only supported fields advertised by the mission node."""
            if error is not None or epoch != self.epoch:
                update(None)
                return
            names = set(reply.result.names)
            fields = [name for name in FIELDS if name in names]
            if not fields:
                update(None)
                return

            def received(reply, error):
                """Validate returned values independently so invalid fields stay unavailable."""
                values = {}
                if error is None:
                    for name, value in zip(fields, reply.values):
                        try:
                            values[name] = FIELDS[name].validate(parameter_value_to_python(value))
                        except ValueError:
                            continue
                update(values or None)

            request = GetParameters.Request(names=fields)
            self.gateway.rpc.call(self.get_parameters, request, received)

        self.gateway.rpc.call(self.list_parameters, ListParameters.Request(depth=1), listed)

    def apply_live(self, edits, respond, rollback):
        """Apply session edits or a rollback in one atomic mission parameter request."""
        if not self.live:
            respond(error=RpcError(-32001, 'Live mission settings are unavailable'))
            return
        if rollback:
            edits = {name: value for name, value in edits.items() if name in self.live}
        elif edits.keys() - self.live.keys():
            respond(error=RpcError(-32001, 'A requested mission setting is unavailable'))
            return
        if not edits:
            respond({'applied': {}, 'effective_values': self.live} if rollback else {})
            return
        self.applying = True
        self.epoch += 1
        values = [Parameter(name, value=value).to_parameter_msg() for name, value in edits.items()]

        def done(reply, error):
            """Report a rejected edit or publish updated values and schedule a fresh poll."""
            self.applying = False
            self.poll_after = 0.0
            if error is not None:
                respond(error=error)
            elif not reply.result.successful:
                respond(error=RpcError(-32002, reply.result.reason, {'reason_code': 'LIVE_SETTINGS_REJECTED'}))
            else:
                if self.live is not None:
                    self.live = {**self.live, **edits}
                self.gateway.publish_parameters()
                respond({'applied': edits, 'effective_values': self.live} if rollback else edits)

        self.gateway.rpc.call(self.set_parameters, SetParametersAtomically.Request(parameters=values), done)

    def close(self):
        """Cancel queued settings work without blocking the gateway on a running task."""
        self.worker.shutdown(wait=False, cancel_futures=True)
