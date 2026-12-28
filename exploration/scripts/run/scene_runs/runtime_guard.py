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


# Programs that serve an X display, by the name the kernel gives them (/proc/<pid>/comm, at most 15 characters).
DISPLAY_SERVERS = ('X', 'Xorg', 'Xvfb', 'Xephyr', 'Xnest', 'Xwayland', 'Xvnc', 'Xtightvnc', 'Xtigervnc', 'Xvkb', 'Xdummy')


def program_name(pid):
    """Name of a running program, '' if the number is free or only a finished program still holds it, None if unknown."""
    try:
        state = Path('/proc/%d/stat' % pid).read_text().rpartition(')')[2].split()[0]
        return '' if state in 'ZX' else Path('/proc/%d/comm' % pid).read_text().strip()
    except (FileNotFoundError, ProcessLookupError):
        return ''
    except (OSError, IndexError):
        return None


def socket_answers(address):
    with socket.socket(socket.AF_UNIX) as sock:
        sock.settimeout(1)
        try:
            sock.connect(address)
        except (FileNotFoundError, ConnectionRefusedError):
            return False
        except OSError:
            return True   # no permission, too busy: somebody may be there
        return True


def clear_stale_display(display, tmp='/tmp'):
    """Remove the lock file and socket a killed X server left behind. A container that is stopped and started again
    keeps them, and its programs get the same small numbers again, so the number in the lock can belong to any other
    program; a new server then refuses the display. Nothing is removed while anything answers on the display, while
    the number in the lock belongs to a display server, or when the files are another user's. Returns what was done."""
    number = int(display.lstrip(':').split('.')[0])
    lock, sock = Path(tmp)/('.X%d-lock' % number), Path(tmp)/'.X11-unix'/('X%d' % number)
    try:
        before = lock.read_text()
        info = lock.lstat()
    except FileNotFoundError:
        return ''
    except (OSError, UnicodeDecodeError) as exc:
        return 'Display %s: %s cannot be read (%s); left as it is.' % (display, lock, exc)
    if any(socket_answers(address) for address in (str(sock), '\0' + str(sock))):
        return 'Display %s: a server is listening; its files are left as they are.' % display
    if not before.strip().isdigit():
        return 'Display %s: %s holds no process number; left as it is.' % (display, lock)
    pid = int(before)
    name = program_name(pid)
    if name is None or name in DISPLAY_SERVERS:
        return 'Display %s: %s belongs to process %d (%s); left as it is.' % (display, lock, pid, name or 'unknown')
    if info.st_uid != os.getuid() or (sock.exists() and sock.lstat().st_uid != os.getuid()):
        return 'Display %s: %s is not of this user; left as it is.' % (display, lock)
    if lock.read_text() != before:
        return 'Display %s: %s has just changed; left as it is.' % (display, lock)
    lock.unlink()
    if sock.is_socket():
        sock.unlink()
    return 'Display %s: removed the lock file of an ended server (process %d, now %s).' % (display, pid, name or 'not running')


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


# What a master holds when nothing but a roslaunch (or roscore) has used it.
FRESH_PARAMS = ('/run_id', '/rosdistro', '/rosversion', '/roslaunch')
FRESH_NODES = ('/rosout',)


def under(name, roots):
    return any(name == root or name.startswith(root.rstrip('/') + '/') for root in roots)


def check_fresh_master(uri, allow=()):
    """Refuse a master that an earlier run or other nodes have used.

    Accepted: roslaunch's own parameters, /rosout, the names in `allow` (and everything below them), and nodes
    that only subscribe (viewers such as `rostopic echo`). Refused: any other parameter (e.g. /use_sim_time,
    /robot1/..., /gazebo/...) and any other node that publishes or offers a service.
    """
    caller = '/scene_runner_startup_check'
    try:
        with xmlrpc.client.ServerProxy(uri, transport=ShortTransport()) as master:
            code, message, names = master.getParamNames(caller)
            if code != 1:
                raise RuntimeError('ROS master at %s: %s' % (uri, message))
            code, message, state = master.getSystemState(caller)
            if code != 1:
                raise RuntimeError('ROS master at %s: %s' % (uri, message))
    except (OSError, xmlrpc.client.Error) as exc:
        raise RuntimeError('No ROS master answers at %s (%s). Nothing was started.' % (uri, exc)) from exc
    params = sorted(n for n in names if not under(n, FRESH_PARAMS + tuple(allow)))
    publishers, _subscribers, services = state
    # Every node publishes /rosout and offers its two logger services: those do not make a viewer a publisher.
    used = [(name, users) for name, users in publishers if name != '/rosout'] + \
           [(name, users) for name, users in services
            if not name.endswith(('/get_loggers', '/set_logger_level'))]
    nodes = sorted({node for _name, users in used for node in users
                    if not under(node, FRESH_NODES + tuple(allow))})
    if params or nodes:
        def some(items):
            return ', '.join(items[:6]) + (' ... (%d in all)' % len(items) if len(items) > 6 else '')
        found = []
        if params:
            found.append('parameters ' + some(params))
        if nodes:
            found.append('nodes ' + some(nodes))
        raise RuntimeError('The ROS master at %s is not fresh: %s. An exploration run needs a master that nothing '
                           'else has used (leftovers of an earlier run would mix with this one). Stop those nodes '
                           'and restart the master (the roslaunch or roscore that owns it). Nothing was started '
                           'or stopped.' % (uri, '; '.join(found)))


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


def say(*words):
    try:
        print(*words, flush=True)
    except OSError:   # the terminal is closed: roslaunch gives up 17 s after Ctrl-C, before this clean-up is over; go on with it
        sys.stdout = open(os.devnull, 'w')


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
        say('Stopping remaining owned processes with SIGTERM:', sorted(owned))
        send(owned, signal.SIGTERM)
        deadline = time.monotonic() + 3.0
        while owned and time.monotonic() < deadline:
            time.sleep(0.1)
            owned = owned_processes(run_dir)
    if owned:
        say('Stopping unresponsive owned processes with SIGKILL:', sorted(owned))
        send(owned, signal.SIGKILL)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)
    ports = commands.add_parser('ports')
    ports.add_argument('port', type=int, nargs='+')
    commands.add_parser('display')
    commands.add_parser('clear-stale-display').add_argument('display')
    master = commands.add_parser('master')
    master.add_argument('uri')
    fresh = commands.add_parser('fresh-master')
    fresh.add_argument('uri')
    fresh.add_argument('allow', nargs='*')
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
    elif args.command == 'clear-stale-display':
        message = clear_stale_display(args.display)
        if message:
            print(message, file=sys.stderr)
    elif args.command == 'master':
        return 0 if master_ready(args.uri) else 1
    elif args.command == 'fresh-master':
        check_fresh_master(args.uri, args.allow)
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
