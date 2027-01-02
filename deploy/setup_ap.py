"""Offline provisioning on a dedicated virtual AP. Never disconnect wlan0."""
import secrets
import subprocess
import time
from pathlib import Path

import dbus

IF = 'yybsetup'
IP = '192.168.77.1'
KEY = Path('/etc/yyb-wifi/setup.key')
UUID = 'aa97b554-5cf4-451f-8d23-4ff31bbfe490'
NM = 'org.freedesktop.NetworkManager'
ROOT = '/org/freedesktop/NetworkManager'
WIFI = '802-11-wireless'
SEC = WIFI + '-security'


def command(*args, check=True):
    return subprocess.run(args, check=check, timeout=15, stdout=subprocess.PIPE,
                          stderr=subprocess.DEVNULL).stdout.strip()


def create():
    if not KEY.exists():
        with KEY.open('x') as f:
            f.write(secrets.token_hex(10)+'\n')
    key = KEY.read_text().strip()
    if len(key) != 20 or KEY.stat().st_mode & 0o077:
        raise RuntimeError('check setup.key')
    profile = {
        'connection': {'id':'Nano-Setup', 'uuid':UUID, 'type':WIFI,
                       'interface-name':IF, 'autoconnect':dbus.Boolean(False)},
        WIFI: {'ssid':dbus.ByteArray(b'Nano-Setup'), 'mode':'ap', 'band':'bg',
               'channel':dbus.UInt32(6), 'security':SEC},
        SEC: {'key-mgmt':'wpa-psk', 'psk':key, 'proto':['rsn'],
              'pairwise':['ccmp'], 'group':['ccmp']},
        'ipv4': {'method':'manual', 'never-default':dbus.Boolean(True),
                 'address-data':dbus.Array([dbus.Dictionary(
                     {'address':IP,'prefix':dbus.UInt32(24)}, signature='sv')], signature='a{sv}')},
        'ipv6': {'method':'ignore'}}
    bus = dbus.SystemBus()
    settings = dbus.Interface(bus.get_object(NM,ROOT+'/Settings'),NM+'.Settings')
    settings.AddConnectionUnsaved(dbus.Dictionary(profile, signature='sa{sv}'))
    command('nmcli','-w','12','con','up','uuid',UUID,'ifname',IF)


RULES = [
    ('iptables','INPUT','-i',IF,'-j','DROP'),
    ('iptables','FORWARD','-i',IF,'-j','DROP'),
    ('iptables','FORWARD','-o',IF,'-j','DROP'),
    ('ip6tables','INPUT','-i',IF,'-j','DROP'),
    ('ip6tables','FORWARD','-i',IF,'-j','DROP'),
    ('ip6tables','FORWARD','-o',IF,'-j','DROP'),
    ('iptables','INPUT','-i',IF,'-p','udp','--sport','68','--dport','67','-j','ACCEPT'),
    ('iptables','INPUT','-i',IF,'-d',IP,'-p','tcp','--dport','18443','-j','ACCEPT'),
]


def firewall(enable):
    for tool, chain, *rule in (RULES if enable else reversed(RULES)):
        command(tool,'-w','2','-I' if enable else '-D',chain,*rule,check=enable)


def cleanup():
    command('nmcli','con','delete','uuid',UUID,check=False)
    if Path('/sys/class/net/'+IF).exists():
        command('iw','dev',IF,'del')
    firewall(False)


def eligible():
    mode = Path('/var/lib/yyb-vision/mode')
    return (Path('/run/yyb-debug-ready').exists() and mode.is_file()
            and mode.read_text().strip() == 'debug'
            and not command('ip','-4','route','show','default','dev','eth0')
            and not command('ip','-4','addr','show','dev','wlan0','scope','global')
            and command('nmcli','radio','wifi') == b'enabled')


def ready_to_start():
    # Don't interrupt association or DHCP. Keep an existing AP until IP success.
    state = command('nmcli','-g','GENERAL.STATE','device','show','wlan0').split()
    return bool(state) and state[0] in (b'30', b'120')


def serve():
    firewall(True)
    command('iw','dev','wlan0','interface','add',IF,'type','__ap')
    command('nmcli','device','set',IF,'autoconnect','no')
    time.sleep(2)
    if not eligible() or not ready_to_start():
        return
    create()
    dhcp = subprocess.Popen(['dnsmasq','--keep-in-foreground','--conf-file=/dev/null',
        '--port=0','--bind-interfaces','--interface='+IF,'--except-interface=lo',
        '--dhcp-range=192.168.77.10,192.168.77.40,255.255.255.0,10m',
        '--dhcp-option=3','--dhcp-option=6','--leasefile-ro'])
    try:
        while eligible() and dhcp.poll() is None and IP.encode() in command(
                'ip','-4','addr','show','dev',IF):
            time.sleep(3)
    finally:
        dhcp.terminate()
        dhcp.wait(timeout=4)


if __name__ == '__main__':
    import sys
    cleanup()
    if sys.argv[1:] != ['--cleanup']:
        since = None
        while True:
            if not eligible():
                since = None
            elif since is None:
                since = time.monotonic()
            elif time.monotonic() - since >= 60 and ready_to_start():
                try:
                    serve()
                finally:
                    cleanup()
                since = None
            time.sleep(3)
