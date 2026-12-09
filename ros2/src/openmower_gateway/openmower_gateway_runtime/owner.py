"""Local configuration and telemetry operations isolated from the ROS I/O loop."""

from concurrent.futures import ThreadPoolExecutor

from openmower_diagnostics.privacy import Privacy

from .settings import Settings
from .wire import RpcError

OWNER_METHODS = frozenset({
    'params.get', 'params.preview', 'params.save',
    'telemetry.get', 'telemetry.preview', 'telemetry.set',
})
PRIVATE_WRITES = frozenset({'params.save', 'telemetry.preview', 'telemetry.set'})


class OwnerConfig:
    def __init__(self, gateway, config_path, data_dir, map_path):
        self.gateway = gateway
        self.settings = None
        self.privacy = Privacy(config_path, data_dir, map_path or None) if config_path else None
        self.worker = ThreadPoolExecutor(max_workers=1, thread_name_prefix='mower-settings')
        self.pending = None
        if config_path:
            try:
                self.settings = Settings(config_path)
            except (OSError, ValueError, RecursionError):
                gateway.get_logger().warning('Application settings could not be loaded from installation YAML')

    def describe_settings(self):
        if self.settings is None:
            return None
        return self.settings.describe()

    def request(self, method, params, packet, request_id):
        if self.pending is not None:
            raise RpcError(-32001, 'A settings operation is already in progress')
        self.pending = (self.worker.submit(self.execute, method, params), packet, request_id, method)

    def execute(self, method, params):
        if method.startswith('params.'):
            if self.settings is None:
                raise RpcError(-32001, 'Installation settings are unavailable')
            if method == 'params.get':
                return self.settings.describe()
            if method == 'params.save':
                return self.settings.save(params)
            result = self.settings.preview(params)
            return result['params'] if method == 'params.set' else result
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
        if self.pending is None or not self.pending[0].done():
            return
        future, packet, request_id, method = self.pending
        self.pending = None
        try:
            result = future.result()
        except RpcError as error:
            self.gateway.rpc.reply(packet, request_id, error=error)
        except (ValueError, RecursionError) as error:
            self.gateway.rpc.reply(packet, request_id, error=RpcError(-32602, str(error)))
        except OSError:
            self.gateway.rpc.reply(packet, request_id, error=RpcError(-32001, 'Local settings storage is unavailable'))
        else:
            if method in ('params.save', 'telemetry.set'):
                self.gateway.publish_parameters()
            self.gateway.rpc.reply(packet, request_id, result)

    def close(self):
        self.worker.shutdown(wait=False, cancel_futures=True)
