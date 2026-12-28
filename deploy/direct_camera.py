"""Forward only the robot camera service to a local browser."""
import ipaddress
import subprocess
import socket


USB = '192.168.55.1'


def endpoint(mode, address=''):
    if mode == '1':
        return USB, 18178
    if mode != '2':
        raise ValueError('请选择 1 或 2')
    ip = ipaddress.IPv4Address(address.strip())
    if str(ip) == USB or not any(ip in ipaddress.ip_network(net)
                                for net in ('10.0.0.0/8', '172.16.0.0/12', '192.168.0.0/16')):
        raise ValueError('请输入 Nano 的 WiFi 局域网 IPv4 地址')
    return str(ip), 18179


def usb_available():
    # Check the local USB network adapter without contacting the robot.
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            sock.connect((USB, 22))
            return sock.getsockname()[0].startswith('192.168.55.')
    except OSError:
        return False


def forward(host, port):
    command = [
        'ssh.exe', '-NT', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=6',
        '-o', 'StrictHostKeyChecking=yes', '-o', 'HostKeyAlias=' + USB,
        '-o', 'ExitOnForwardFailure=yes', '-o', 'ServerAliveInterval=10',
        '-o', 'ServerAliveCountMax=3', '-L', f'127.0.0.1:{port}:127.0.0.1:8090',
        'jetson@' + host]
    return subprocess.Popen(command)
