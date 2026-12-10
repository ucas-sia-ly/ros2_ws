import json
from types import SimpleNamespace

import pytest

from console import ssh_proxy


def test_discovery_keeps_only_bounded_private_networks(monkeypatch):
    rows = [
        {'address': '172.20.10.9', 'prefix': 28},
        {'address': '192.168.8.100', 'prefix': 16},
        {'address': '169.254.1.2', 'prefix': 16},
        {'address': '8.8.8.8', 'prefix': 24},
    ]
    monkeypatch.setattr(ssh_proxy.subprocess, 'run', lambda *a, **k: SimpleNamespace(stdout=json.dumps(rows)))
    assert [str(n) for n in ssh_proxy.networks()] == ['172.20.10.0/28', '192.168.8.0/24']


def test_robot_identity_must_match_pinned_key(monkeypatch, tmp_path):
    monkeypatch.setattr(ssh_proxy, 'SSH_DIR', tmp_path)
    (tmp_path / 'known_hosts').write_text('another-car ssh-ed25519 wrong\ncar-190754118 ssh-ed25519 trusted\n')
    assert ssh_proxy.host_key() == 'trusted'
    monkeypatch.setattr(ssh_proxy.subprocess, 'run', lambda *a, **k: SimpleNamespace(stdout='172.20.10.2 ssh-ed25519 wrong\n'))
    assert ssh_proxy.match_key(['172.20.10.2'], 'trusted') is None
    monkeypatch.setattr(ssh_proxy.subprocess, 'run', lambda *a, **k: SimpleNamespace(stdout='172.20.10.3 ssh-ed25519 trusted\n'))
    assert ssh_proxy.match_key(['172.20.10.3'], 'trusted') == '172.20.10.3'


def test_discovery_does_not_accept_another_ssh_device(monkeypatch, tmp_path):
    import ipaddress
    monkeypatch.setattr(ssh_proxy, 'SSH_DIR', tmp_path)
    monkeypatch.setattr(ssh_proxy, 'host_key', lambda: 'trusted')
    monkeypatch.setattr(ssh_proxy, 'networks', lambda: [ipaddress.ip_network('172.20.10.0/28')])
    monkeypatch.setattr(ssh_proxy, 'open_port', lambda address: address)
    monkeypatch.setattr(ssh_proxy, 'match_key', lambda *a: None)
    with pytest.raises(RuntimeError, match='same hotspot'):
        ssh_proxy.find()
    assert not (tmp_path / 'last_address.json').exists()


def test_discovery_retries_configured_address_after_network_change(monkeypatch, tmp_path):
    import ipaddress
    monkeypatch.setattr(ssh_proxy, 'SSH_DIR', tmp_path)
    (tmp_path / 'last_address.json').write_text(json.dumps({'address': '172.20.10.2'}))
    (tmp_path / 'config').write_text('Host car-190754118\n  HostName 192.168.8.186\n')
    monkeypatch.setattr(ssh_proxy, 'host_key', lambda: 'trusted')
    monkeypatch.setattr(ssh_proxy, 'networks', lambda: [ipaddress.ip_network('192.168.8.0/24')])
    monkeypatch.setattr(ssh_proxy, 'match_key', lambda addresses, key: addresses[0] if addresses == ['192.168.8.186'] else None)
    assert ssh_proxy.find() == '192.168.8.186'
    assert json.loads((tmp_path / 'last_address.json').read_text())['address'] == '192.168.8.186'


def test_matching_key_is_kept_when_other_hosts_time_out(monkeypatch):
    def timeout(*args, **kwargs):
        raise ssh_proxy.subprocess.TimeoutExpired(args[0], 5, output=b'192.168.8.186 ssh-ed25519 trusted\n')
    monkeypatch.setattr(ssh_proxy.subprocess, 'run', timeout)
    assert ssh_proxy.match_key(['192.168.8.186', '192.168.8.185'], 'trusted') == '192.168.8.186'


def test_verified_cached_address_skips_slow_adapter_discovery(monkeypatch, tmp_path):
    monkeypatch.setattr(ssh_proxy, 'SSH_DIR', tmp_path)
    (tmp_path / 'last_address.json').write_text(json.dumps({'address': '192.168.8.186'}))
    monkeypatch.setattr(ssh_proxy, 'host_key', lambda: 'trusted')
    monkeypatch.setattr(ssh_proxy, 'match_key', lambda addresses, key: addresses[0])
    def unexpected_discovery():
        raise AssertionError('A verified known address needs no adapter enumeration')
    monkeypatch.setattr(ssh_proxy, 'networks', unexpected_discovery)
    assert ssh_proxy.find() == '192.168.8.186'
