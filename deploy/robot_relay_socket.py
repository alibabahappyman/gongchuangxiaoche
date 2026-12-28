"""Pass a connected, small-MSS IPv4 socket to OpenSSH on mobile uplinks."""
import array
import socket
import sys

with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as relay:
    relay.setsockopt(socket.IPPROTO_TCP, socket.TCP_MAXSEG, 1100)
    relay.settimeout(9)
    relay.connect((sys.argv[1], int(sys.argv[2])))
    relay.setblocking(True)
    with socket.socket(fileno=1) as channel:
        channel.sendmsg([b'x'], [(socket.SOL_SOCKET, socket.SCM_RIGHTS,
                                  array.array('i', [relay.fileno()]))])
