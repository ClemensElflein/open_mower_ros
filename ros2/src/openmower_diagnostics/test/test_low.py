import base64
import os

from openmower_diagnostics.catalog import FAULTS
from openmower_diagnostics.health import assess
from openmower_diagnostics.low import LowCapture, LowOutbox, encode_contribution, upload_payload
from openmower_diagnostics.low_policy import WINDOW, low_deployment, packet_window
from openmower_diagnostics.privacy import Privacy, _https_address


def config_for_key(identifier, key_bytes):
    """Encode the test public key and identifier in a receiver configuration."""
    return (bytes([identifier]) + bytes.fromhex('0020000100010020') + key_bytes).hex()


def local_profile():
    """Build a disposable two-aggregator profile with independent measurement tasks."""
    task = base64.urlsafe_b64encode(os.urandom(32)).decode().rstrip('=')
    return {
        'schema': 1, 'protocol': 'DAP-09+RFC9458',
        'leader': 'https://leader.example/dap', 'helper': 'https://helper.example/dap',
        'relay': 'https://relay.example/project', 'leader_operator': 'aggregation A',
        'helper_operator': 'aggregation B', 'relay_operator': 'relay C', 'key_config': 'a1' * 40,
        'tasks': {'esc_heat': {'task': task, 'leader_hpke': config_for_key(1, os.urandom(32)),
                               'helper_hpke': config_for_key(2, os.urandom(32))}},
        'min_batch': 100, 'min_cell': 20, 'window_seconds': WINDOW,
    }


def test_low_requires_independent_operators_keys_and_approved_task(monkeypatch, tmp_path):
    """Reject shared operators, repeated keys and reused metric tasks."""
    import copy

    profile = local_profile()
    monkeypatch.setattr('openmower_diagnostics.low_policy.root_deployment', lambda _: (profile, 'a' * 64))
    assert low_deployment(_https_address)['tasks'] == profile['tasks']
    profile['helper_operator'] = 'aggregation a'
    assert not low_deployment(_https_address)
    profile['helper_operator'] = 'aggregation B'
    copied = copy.deepcopy(profile['tasks']['esc_heat'])
    profile['tasks']['hardware_feedback'] = copied
    assert not low_deployment(_https_address), 'Each metric needs its own independent task'
    del profile['tasks']['hardware_feedback']
    profile['tasks']['esc_heat']['helper_hpke'] = '02' + profile['tasks']['esc_heat']['leader_hpke'][2:]
    assert not low_deployment(_https_address), 'Different key IDs cannot conceal repeated public keys'


def test_low_uses_only_new_typed_observations_and_allowlisted_bins(tmp_path):
    """Count only fresh, typed observations in the permitted categories."""
    cfg = tmp_path / 'mower_params.yaml'
    cfg.write_text('schema_version: 3\nhardware: {profile: simulation}\n')
    start = WINDOW * 20000
    now = [start + 3]
    recorded = []

    class Sink:
        """Collect metric windows in memory for comparison with the input observations."""

        @staticmethod
        def offer(window, bins):
            """Capture the window and its categories without writing a report."""
            recorded.append((window, bins))

    capture = LowCapture(Sink(), {'hardware_feedback', 'esc_heat', 'gnss_position'}, clock=lambda: now[0])
    observations = {'hardware': {'at': start + 1, 'online': True, 'motor_hot': True},
                    'localization': {'at': start + 3, 'position_valid': True, 'datum': 'SECRET'}}
    status = lambda: assess(cfg, tmp_path, observations=observations, now=now[0])
    capture.observe(status())
    assert capture.bins == {'gnss_position': 1}
    now[0] += 1
    observations['hardware'].update(at=now[0], online=True, motor_hot=False, code='XBOT_PEER_UNAVAILABLE')
    assert observations['hardware']['code'] in FAULTS
    capture.observe(status())
    now[0] += 1
    observations['localization'].update(at=now[0], position_valid=False)
    capture.observe(status())
    now[0] = start + WINDOW + 2
    capture.observe(status())
    assert recorded == [(start, {'gnss_position': 0, 'hardware_feedback': 1, 'esc_heat': 0})]


def test_low_consent_and_same_report_across_restart(monkeypatch, tmp_path):
    """Check consent, identical retry payloads and the one-report limit per window."""
    cfg = tmp_path / 'mower_params.yaml'
    cfg.write_text('schema_version: 3\nhardware: {profile: simulation}\n')
    profile = {**local_profile(), 'revision': 'ab' * 32}
    root_codec = tmp_path / 'test-codec'
    root_codec.touch()
    monkeypatch.setattr('openmower_diagnostics.privacy.LOW_CODEC', root_codec)
    monkeypatch.setattr('openmower_diagnostics.privacy.low_deployment', lambda _: profile)
    owner = Privacy(cfg, tmp_path)
    assert owner.low_grant() == (None, {})
    preview = owner.preview('LOW')
    assert preview['aggregators'] == [profile['leader'], profile['helper']]
    assert preview['metrics'] == {'esc_heat': ('normal', 'hot')}
    assert owner.set_level('LOW', preview['confirmation'])['outbound_level'] == 'LOW'
    epoch, _ = owner.low_grant()
    start = WINDOW * 20000
    now = [start + WINDOW + 150]
    attempts = []

    def fail(report, revision):
        """Record the payload and consent revision before simulating delivery failure."""
        attempts.append((report, revision))
        raise ConnectionError('unreachable')

    encoded = []
    actual = os.environ.get('OPENMOWER_TEST_LOW_CODEC')

    def encode(task, timestamp, bin_number):
        """Capture each new packet so retries can be compared byte for byte."""
        if actual:
            packet = encode_contribution(task, timestamp, bin_number, codec=actual)
        else:
            packet = b'abcd' * 4 + timestamp.to_bytes(8, 'big') + b'opaque-test-packet'
        encoded.append(packet)
        return packet

    for idx in range(4):
        instance = LowOutbox(owner, epoch, clock=lambda: now[0], encoder=encode, exchange=fail)
        instance.prepare(start, {'esc_heat': 1})
        instance.attempt()
        instance.close()
        if idx == 0:
            assert len(encoded) == 1
            assert packet_window(encoded[0]) == start
    assert attempts == [(upload_payload('esc_heat', encoded[0]), 'ab' * 32)] * 3

    now[0] += WINDOW
    instance = LowOutbox(owner, epoch, clock=lambda: now[0], encoder=encode, exchange=fail)
    instance.prepare(start + WINDOW, {'esc_heat': 0})
    assert owner.low_queue.is_dir()
    assert owner.set_level('NONE')['outbound_level'] == 'NONE'
    instance.attempt()
    instance.close()
    assert len(attempts) == 3
    assert not owner.low_queue.exists()

    owner.set_level('LOW', owner.preview('LOW')['confirmation'])
    epoch, _ = owner.low_grant()
    instance = LowOutbox(owner, epoch, clock=lambda: now[0], encoder=encode, exchange=fail)
    instance.prepare(start + WINDOW, {'esc_heat': 0})
    instance.attempt()
    instance.close()
    assert len(attempts) == 3
    assert len(encoded) == 2, 'An opt-out and opt-in cannot repeat a spent metric window'
