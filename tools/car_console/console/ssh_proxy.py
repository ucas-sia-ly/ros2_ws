"""Find the pinned robot on this PC's LAN, then carry SSH directly to it.

Adapted from the existing Linux find_car_190754118.py. No relay host is used.
"""

import concurrent.futures
import ipaddress
import json
import os
from pathlib import Path
import socket
import subprocess
import sys
import threading

ROOT = Path(__file__).resolve().parents[1]
SSH_DIR = ROOT / 'data' / 'ssh'
NATIVE = Path(os.environ.get('WINDIR', 'C:/Windows')) / 'System32/OpenSSH'


def networks():
    command = """$ErrorActionPreference='Stop'; @(Get-NetIPConfiguration | Where-Object { $_.IPv4DefaultGateway -and $_.NetAdapter.Status -eq 'Up' } | ForEach-Object { $_.IPv4Address | ForEach-Object { @{address=$_.IPAddress; prefix=$_.PrefixLength} } }) | ConvertTo-Json -Compress"""
    result = subprocess.run(
        ['powershell.exe', '-NoProfile', '-NonInteractive', '-Command', command],
        text=True, capture_output=True, timeout=10, check=True,
        creationflags=0x08000000,
    )
    rows = json.loads(result.stdout or '[]')
    if isinstance(rows, dict):
        rows = [rows]
    found = []
    for row in rows:
        address = ipaddress.ip_address(row['address'])
        if address.version == 4 and address.is_private and not address.is_link_local:
            # Bound discovery to the PC's local /24 or smaller subnet.
            found.append(ipaddress.ip_network(f"{address}/{max(24, int(row['prefix']))}", strict=False))
    return found


def host_key():
    for line in (SSH_DIR / 'known_hosts').read_text().splitlines():
        fields = line.split()
        if len(fields) >= 3 and 'car-190754118' in fields[0].split(',') and fields[1] == 'ssh-ed25519':
            return fields[2]
    raise RuntimeError('Robot host key missing from data/ssh/known_hosts')


def open_port(address):
    try:
        with socket.create_connection((str(address), 22), timeout=.4):
            return str(address)
    except OSError:
        return None


def match_key(addresses, expected):
    if not addresses:
        return None
    try:
        result = subprocess.run(
            [str(NATIVE / 'ssh-keyscan.exe'), '-T', '2', '-t', 'ed25519', *addresses],
            text=True, capture_output=True, timeout=5,
            creationflags=0x08000000,
        )
        output = result.stdout
    except subprocess.TimeoutExpired as error:
        output = error.stdout or ''
        if isinstance(output, bytes):
            output = output.decode(errors='replace')
    for line in output.splitlines():
        fields = line.split()
        if len(fields) >= 3 and fields[1] == 'ssh-ed25519' and fields[2] == expected:
            return str(ipaddress.ip_address(fields[0]))
    return None


def find():
    expected = host_key()
    cache = SSH_DIR / 'last_address.json'
    hints = []
    try:
        hints.append(json.loads(cache.read_text())['address'])
    except (OSError, ValueError, KeyError):
        pass
    try:
        for line in (SSH_DIR / 'config').read_text().splitlines():
            fields = line.split()
            if len(fields) == 2 and fields[0].lower() == 'hostname':
                hints.append(fields[1])
    except OSError:
        pass
    for hint in dict.fromkeys(hints):
        try:
            address = ipaddress.ip_address(hint)
            if address.is_private and not address.is_link_local:
                found = match_key([str(address)], expected)
                if found:
                    cache.write_text(json.dumps({'address': found}))
                    return found
        except (OSError, ValueError, subprocess.SubprocessError):
            continue
    subnets = networks()
    addresses = sorted({str(ip) for net in subnets for ip in net.hosts()})
    with concurrent.futures.ThreadPoolExecutor(max_workers=48) as pool:
        live = [value for value in pool.map(open_port, addresses) if value]
    found = match_key(live, expected)
    if not found:
        raise RuntimeError('Robot not found on this Wi-Fi. Connect Windows and robot to the same hotspot or router.')
    cache.write_text(json.dumps({'address': found}))
    return found


def forward(address):
    # Windows select() cannot read pipe handles, so use a thread for stdin.
    with socket.create_connection((address, 22), timeout=5) as connection:
        connection.settimeout(None)

        def upload():
            try:
                while data := sys.stdin.buffer.read1(65536):
                    connection.sendall(data)
                connection.shutdown(socket.SHUT_WR)
            except OSError:
                pass

        threading.Thread(target=upload, daemon=True).start()
        while data := connection.recv(65536):
            sys.stdout.buffer.write(data)
            sys.stdout.buffer.flush()


def main():
    address = find()
    if '--find' in sys.argv:
        print(address)
    else:
        forward(address)


if __name__ == '__main__':
    try:
        main()
    except Exception as error:
        print(str(error), file=sys.stderr)
        raise SystemExit(1)
