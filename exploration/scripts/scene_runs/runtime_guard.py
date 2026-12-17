#!/usr/bin/env python3
"""Display/startup checks and cleanup scoped to one scene run (no robot control)."""
import argparse
import ctypes
import os
from pathlib import Path
import signal
import socket
import sys
import time
import xmlrpc.client


def check_ports(ports):
    sockets = []
    try:
        for port in ports:
            sock = socket.socket()
            sockets.append(sock)
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            try:
                sock.bind(('127.0.0.1', port))
            except OSError as exc:
                raise RuntimeError('Port %d is already in use; stop the existing run '
                                   'or choose another SKID_SLOT. Nothing was stopped.' % port) from exc
    finally:
        for sock in sockets:
            sock.close()


def display_ready():
    lib = ctypes.CDLL('libX11.so.6')
    lib.XOpenDisplay.argtypes = [ctypes.c_char_p]
    lib.XOpenDisplay.restype = ctypes.c_void_p
    lib.XCloseDisplay.argtypes = [ctypes.c_void_p]
    display = lib.XOpenDisplay(None)
    if display:
        lib.XCloseDisplay(display)
    return bool(display)


class ShortTransport(xmlrpc.client.Transport):
    def make_connection(self, host):
        connection = super().make_connection(host)
        connection.timeout = 0.5
        return connection


def master_ready(uri):
    try:
        with xmlrpc.client.ServerProxy(uri, transport=ShortTransport()) as master:
            return master.getPid('/scene_runner_startup_check')[0] == 1
    except (OSError, xmlrpc.client.Error):
        return False


def simulation_time_ready(uri):
    try:
        with xmlrpc.client.ServerProxy(uri, transport=ShortTransport()) as master:
            result = master.getParam('/scene_runner_startup_check', '/use_sim_time')
            return result[0] == 1 and result[2] is True
    except (OSError, xmlrpc.client.Error, IndexError, TypeError):
        return False


def identity(pid):
    try:
        # comm may contain spaces / parentheses; fields after its final ')' start at state.
        fields = Path('/proc/%d/stat' % pid).read_text().rsplit(')', 1)[1].split()
        return None if fields[0] == 'Z' else fields[19]  # starttime (field 22)
    except (OSError, IndexError):
        return None


def owned_processes(run_dir):
    if not run_dir or not Path(run_dir).is_absolute():
        raise ValueError('An absolute unique run directory is required for cleanup')
    marker = ('SKID_SCENE_RUN_ID=' + run_dir).encode()
    owned = {}
    for entry in Path('/proc').iterdir():
        if not entry.name.isdigit():
            continue
        pid = int(entry.name)
        if pid in (os.getpid(), os.getppid()):
            continue
        try:
            stamp = identity(pid)
            if stamp and marker in (entry / 'environ').read_bytes().split(b'\0'):
                owned[pid] = stamp
        except OSError:
            pass
    return owned


def send(owned, sig):
    for pid, stamp in owned.items():
        if identity(pid) != stamp:  # Do not signal a reused PID.
            continue
        try:
            os.kill(pid, sig)
        except ProcessLookupError:
            pass


def stop_run(run_dir, launch_pid, grace=20.0):
    owned = owned_processes(run_dir)
    if launch_pid in owned:
        send({launch_pid: owned[launch_pid]}, signal.SIGINT)
    else:
        send(owned, signal.SIGINT)
    deadline = time.monotonic() + grace
    orphan_interrupt_sent = False
    while owned and time.monotonic() < deadline:
        if launch_pid not in owned and not orphan_interrupt_sent:
            send(owned, signal.SIGINT)
            orphan_interrupt_sent = True
        time.sleep(0.1)
        owned = owned_processes(run_dir)
    if owned:
        print('Stopping remaining owned processes with SIGTERM:', sorted(owned), flush=True)
        send(owned, signal.SIGTERM)
        deadline = time.monotonic() + 3.0
        while owned and time.monotonic() < deadline:
            time.sleep(0.1)
            owned = owned_processes(run_dir)
    if owned:
        print('Stopping unresponsive owned processes with SIGKILL:', sorted(owned), flush=True)
        send(owned, signal.SIGKILL)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)
    ports = commands.add_parser('ports')
    ports.add_argument('port', type=int, nargs='+')
    commands.add_parser('display')
    master = commands.add_parser('master')
    master.add_argument('uri')
    sim_time = commands.add_parser('sim-time')
    sim_time.add_argument('uri')
    stop = commands.add_parser('stop')
    stop.add_argument('run_dir')
    stop.add_argument('launch_pid', type=int)
    args = parser.parse_args()
    if args.command == 'ports':
        check_ports(args.port)
    elif args.command == 'display':
        return 0 if display_ready() else 1
    elif args.command == 'master':
        return 0 if master_ready(args.uri) else 1
    elif args.command == 'sim-time':
        return 0 if simulation_time_ready(args.uri) else 1
    else:
        stop_run(args.run_dir, args.launch_pid)
    return 0


if __name__ == '__main__':
    try:
        sys.exit(main())
    except (RuntimeError, ValueError) as error:
        print(str(error), file=sys.stderr)
        sys.exit(2)
