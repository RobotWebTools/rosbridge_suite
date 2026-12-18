"""Minimal WebSocket client for tests which need control over reading."""
import base64
import json
import os
import socket
import struct

OP_TEXT = 0x1
OP_CLOSE = 0x8


class RawWebSocket:
    """Minimal WebSocket client which only reads when told to."""

    def __init__(self, port, rcvbuf=None):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        if rcvbuf is not None:
            # has to be set before connecting to limit the TCP window
            self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, rcvbuf)
        self.sock.connect(('127.0.0.1', port))
        key = base64.b64encode(os.urandom(16)).decode()
        self.sock.sendall((
            'GET / HTTP/1.1\r\n'
            'Host: 127.0.0.1:%d\r\n'
            'Upgrade: websocket\r\n'
            'Connection: Upgrade\r\n'
            'Sec-WebSocket-Key: %s\r\n'
            'Sec-WebSocket-Version: 13\r\n\r\n' % (port, key)).encode())
        self.buf = b''
        while b'\r\n\r\n' not in self.buf:
            self.buf += self._recv()
        header, self.buf = self.buf.split(b'\r\n\r\n', 1)
        assert b' 101 ' in header.split(b'\r\n')[0], header

    def _recv(self):
        data = self.sock.recv(65536)
        if not data:
            raise EOFError('connection closed')
        return data

    def send_frame(self, opcode, payload):
        mask = os.urandom(4)
        header = bytes([0x80 | opcode])
        if len(payload) < 126:
            header += bytes([0x80 | len(payload)])
        elif len(payload) < 65536:
            header += bytes([0x80 | 126]) + struct.pack('!H', len(payload))
        else:
            header += bytes([0x80 | 127]) + struct.pack('!Q', len(payload))
        masked = bytes(b ^ mask[i % 4] for i, b in enumerate(payload))
        self.sock.sendall(header + mask + masked)

    def send_json(self, msg):
        self.send_frame(OP_TEXT, json.dumps(msg).encode())

    def close(self):
        self.send_frame(OP_CLOSE, struct.pack('!H', 1000))

    def _read(self, n):
        # joined once: appending to self.buf is quadratic for large messages
        chunks = [self.buf]
        have = len(self.buf)
        while have < n:
            chunks.append(self._recv())
            have += len(chunks[-1])
        data = b''.join(chunks)
        self.buf = data[n:]
        return data[:n]

    def recv_frame(self):
        b0, b1 = self._read(2)
        length = b1 & 0x7f
        if length == 126:
            length, = struct.unpack('!H', self._read(2))
        elif length == 127:
            length, = struct.unpack('!Q', self._read(8))
        return b0 & 0x0f, self._read(length)
