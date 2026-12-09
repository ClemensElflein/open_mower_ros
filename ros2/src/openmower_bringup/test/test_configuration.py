from pathlib import Path
import hashlib
import zipfile

import pytest

from openmower_bringup.backup import backup, restore
from openmower_bringup.configuration import ConfigError, import_legacy, literal_environment, native_bridge_settings, read_yaml, write_config

REPO = Path(__file__).resolve().parents[4]


def stock(tmp_path):
    resource = tmp_path / 'legacy'
    resource.mkdir()
    (resource / 'params').symlink_to(REPO / 'src/open_mower/params')
    (resource / '_params.launch').symlink_to(REPO / 'src/open_mower/launch/include/_params.launch')
    return resource


def test_standard_yaml_overlay_and_compare_and_swap(tmp_path):
    source = tmp_path / 'mower_params.yaml'
    source.write_text('ll:\n  services:\n    diff_drive:\n      ticks_per_m: 2000\nvendor: {custom: true}\n')
    cfg = import_legacy(tmp_path, 'YardForce500', 'v1', 'xesc_2040', stock(tmp_path))
    assert cfg['parameters']['vendor']['custom']
    native = native_bridge_settings(cfg)
    assert 'board_port=/dev/ttyAMA0' in native and 'wheel_ticks_per_m=2000' in native
    dst = tmp_path / 'new/mower_params.yaml'
    old_hash = write_config(dst, cfg)
    assert old_hash == write_config(dst, cfg)
    cfg['nodes']['mission'] = {'mode': 'manual'}
    with pytest.raises(ConfigError):
        write_config(dst, cfg, 'outdated')
    new_hash = write_config(dst, cfg, old_hash)
    assert new_hash == hashlib.sha256(dst.read_bytes()).hexdigest()
    assert dst.stat().st_mode & 0o077 == 0
    assert source.read_text().startswith('ll:')


def test_custom_import_preserves_unknown_and_v2_local_gps(tmp_path):
    (tmp_path / 'custom_params.yaml').write_text('ll: {services: {gps: {absolute_coords: false}}}\ncustom_gain: 0.3\n')
    cfg = import_legacy(tmp_path, 'CUSTOM', 'v2', 'custom', tmp_path)
    assert cfg['telemetry']['level'] == 'NONE'
    assert cfg['parameters']['custom_gain'] == 0.3
    assert not cfg['parameters']['ll']['services']['gps']['absolute_coords']


def test_invalid_and_duplicate_config_rejected_without_leaking(tmp_path):
    duplicate = tmp_path / 'bad.yaml'
    duplicate.write_text('mqtt: SECRET\nmqtt: OTHER\n')
    with pytest.raises(ConfigError, match='duplicate') as error:
        read_yaml(duplicate)
    assert 'SECRET' not in str(error.value)
    script = tmp_path / 'mower_config.sh'
    script.write_text('OM_NAME=$(touch should-not-exist)\n')
    with pytest.raises(ConfigError):
        literal_environment(script)


def test_private_backup_restores_both_trees_without_replacing_live_data(tmp_path):
    config, data = tmp_path / 'config', tmp_path / 'data'
    config.mkdir()
    data.mkdir()
    (config / 'mower_params.yaml').write_text('test: secret')
    (data / 'map.json').write_text('{}')
    archive = tmp_path / 'copy.zip'
    backup(config, data, archive)
    assert archive.stat().st_mode & 0o077 == 0
    restore(archive, tmp_path / 'restored')
    assert (tmp_path / 'restored/config/mower_params.yaml').read_text() == 'test: secret'
    assert (tmp_path / 'restored/data/map.json').read_text() == '{}'
    with pytest.raises(ConfigError):
        restore(archive, data)
    with zipfile.ZipFile(archive, 'a') as z:
        z.writestr('../outside','broken')
    with pytest.raises(ConfigError):
        restore(archive, tmp_path / 'bad')
    assert not (tmp_path / 'bad').exists()
