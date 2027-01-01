"""Rotate on each systemd restart, including a stalled SSH handshake."""
import os
from pathlib import Path

PORTS = (443, 2222, 22)
HOST = '8.217.153.127'


def next_port(path):
    try:
        index = int(path.read_text()) % len(PORTS)
    except (FileNotFoundError, ValueError):
        index = 0
    path.write_text(str((index + 1) % len(PORTS)))
    return PORTS[index]


def command(port):
    # All listeners terminate at the same sshd. Pin the existing known_hosts entry.
    return ['/usr/bin/ssh', '-fNT', '-i', '/home/jetson/.ssh/robot_ecs_relay_ed25519',
            '-o', 'ProxyCommand=/usr/bin/python3 /usr/local/lib/robot_relay_socket.py %h %p',
            '-o', 'ProxyUseFdpass=yes', '-o', 'BatchMode=yes',
            '-o', 'HostKeyAlias=[{}]:443'.format(HOST), '-o', 'StrictHostKeyChecking=yes',
            '-o', 'ConnectTimeout=6', '-o', 'ExitOnForwardFailure=yes',
            '-o', 'ServerAliveInterval=5', '-o', 'ServerAliveCountMax=3',
            '-p', str(port), '-R', '127.0.0.1:18000:127.0.0.1:8000',
            '-R', '127.0.0.1:18090:127.0.0.1:8090', 'robotrelay@' + HOST]


if __name__ == '__main__':
    port = next_port(Path('/run/robot-ecs-tunnel/next'))
    print('Connecting to ECS on TCP', port, flush=True)
    args = command(port)
    os.execv(args[0], args)
