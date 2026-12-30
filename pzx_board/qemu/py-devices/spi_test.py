#!/usr/bin/env python3
"""SPI test client for the QEMU pzx-spi-slave-test device.

The QEMU slave is the *server*: it creates a listening Unix stream socket
(default /tmp/spi_test.sock, override with SPI_TEST_SOCK_PATH) when the
machine is initialized and accepts this client lazily, so QEMU starts fine
even when no client is running yet.

Bytes go over the socket raw, with no header/framing at all:

    QEMU  --[4 MOSI bytes]-->      spi_test.py
    QEMU  <--[4 inverted bytes]--  spi_test.py

Every time this client has received 4 bytes it bitwise-inverts them
(xor 0xFF) and sends the 4 bytes straight back.

Usage:
    python3 spi_test.py [-v] [--path SOCKET]

Environment:
    SPI_TEST_SOCK_PATH   socket path (default /tmp/spi_test.sock)
    SPI_TEST_VERBOSE=1   same as -v
"""
import argparse
import os
import socket
import time

BLOCK_SIZE = 4
DEFAULT_SOCKET_PATH = "/tmp/spi_test.sock"


def recv_exact(sock: socket.socket, size: int) -> bytes:
    data = bytearray()
    while len(data) < size:
        chunk = sock.recv(size - len(data))
        if not chunk:
            raise ConnectionError("QEMU disconnected")
        data.extend(chunk)
    return bytes(data)


def connect_retry(path: str) -> socket.socket:
    """Keep trying until the QEMU slave socket is ready and accepts us."""
    while True:
        sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        try:
            sock.connect(path)
            print(f"connected to QEMU spi slave: {path}", flush=True)
            return sock
        except (FileNotFoundError, ConnectionRefusedError):
            sock.close()
            time.sleep(0.25)


def serve(sock: socket.socket, verbose: bool) -> None:
    while True:
        data = recv_exact(sock, BLOCK_SIZE)
        reply = bytes((~b) & 0xFF for b in data)
        sock.sendall(reply)
        if verbose:
            print(f"rx: {' '.join(f'{b:02X}' for b in data)} "
                  f"-> tx: {' '.join(f'{b:02X}' for b in reply)}",
                  flush=True)


def main() -> None:
    ap = argparse.ArgumentParser(
        description="Client for the QEMU pzx-spi-slave-test SPI slave")
    ap.add_argument("--path",
                    default=os.environ.get("SPI_TEST_SOCK_PATH",
                                           DEFAULT_SOCKET_PATH),
                    help="socket path used by the QEMU slave "
                         "(default: %(default)s)")
    ap.add_argument("-v", "--verbose",
                    action="store_true",
                    default=os.environ.get("SPI_TEST_VERBOSE") == "1",
                    help="print every 4-byte exchange")
    args = ap.parse_args()

    try:
        while True:
            with connect_retry(args.path) as sock:
                try:
                    serve(sock, args.verbose)
                except OSError:
                    print("QEMU disconnected, reconnecting...", flush=True)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
