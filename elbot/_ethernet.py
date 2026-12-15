"""Plain ELBOT ASCII over TCP, with the same byte stream API as serial."""
import socket


class Ethernet:
    def __init__(self, host, port):
        self.sock = socket.create_connection((host, port), timeout=3)
        try:
            self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            self.sock.settimeout(.025)
            self.pending = bytearray()
        except BaseException:
            self.close()
            raise

    def write(self, frame):
        self.sock.sendall(frame)
        return len(frame)

    def read(self, size):
        if not self.pending:
            try:
                chunk = self.sock.recv(4096)
            except socket.timeout:
                return b''
            if not chunk:
                raise ConnectionError('Controller closed the TCP connection')
            self.pending.extend(chunk)
        data = bytes(self.pending[:size])
        del self.pending[:size]
        return data

    def close(self):
        self.sock.close()
