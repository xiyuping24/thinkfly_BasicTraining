"""Private datagram transport shared by the two simulation adapters (Linux)."""
import json
import os
import socket
import struct

class Wire:
    def __init__(self, directory, local, peer):
        self.sock = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 524288)
        self.sock.setblocking(False)
        self.sock.bind(os.path.join(directory, local))
        self.peer = os.path.join(directory, peer)

    def send(self, kind, fields, data=b''):
        header = json.dumps([kind, fields], allow_nan=False, separators=(',', ':')).encode()
        try:
            self.sock.sendto(struct.pack('!I', len(header)) + header + data, self.peer)
        except (FileNotFoundError, BlockingIOError, ConnectionRefusedError):
            pass  # Peer starting, exiting or overloaded. Never replay stale controls.

    def read(self):
        for _ in range(256):
            try:
                packet = self.sock.recv(262144)
            except BlockingIOError:
                return
            if len(packet) < 4:
                continue
            size = struct.unpack_from('!I', packet)[0]
            if size > len(packet)-4:
                continue
            kind, fields = json.loads(packet[4:4+size])
            yield kind, fields, packet[4+size:]
