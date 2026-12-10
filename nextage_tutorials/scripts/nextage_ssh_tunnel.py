#!/usr/bin/env python3
"""Start the NEXTAGE reader with a local SSH tunnel."""

import argparse
import os
import signal
import socket
import subprocess
import sys
import time


def port_open(port):
    try:
        with socket.create_connection(("127.0.0.1", port), timeout=0.2):
            return True
    except OSError:
        return False


def stop(process):
    if process is None or process.poll() is not None:
        return
    process.terminate()
    try:
        process.wait(timeout=2)
    except subprocess.TimeoutExpired:
        process.kill()
        process.wait()


def interrupt(_signum, _frame):
    raise KeyboardInterrupt


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--manage-ssh", type=str.lower, choices=("true", "false"), required=True)
    parser.add_argument("--target", required=True)
    parser.add_argument("--known-hosts", default="")
    parser.add_argument("--qnx-host", required=True)
    parser.add_argument("--nameservice-port", type=int, required=True)
    parser.add_argument("--service-port", type=int, required=True)
    parser.add_argument("reader", nargs=argparse.REMAINDER)
    args = parser.parse_args()
    reader_command = args.reader[1:] if args.reader[:1] == ["--"] else args.reader
    if not reader_command:
        parser.error("expected the NEXTAGE reader command")

    if args.manage_ssh == "false" or args.service_port == 0:
        os.execv(reader_command[0], reader_command)

    ports = (args.nameservice_port, args.service_port)
    if any(port < 1 or port > 65535 for port in ports) or len(set(ports)) != 2:
        parser.error("the two SSH forwarding ports must be distinct and in [1, 65535]")
    open_ports = [port for port in ports if port_open(port)]
    if len(open_ports) == len(ports):
        print(f"Reusing NEXTAGE forwards on localhost ports {ports[0]} and {ports[1]}", flush=True)
        os.execv(reader_command[0], reader_command)
    if open_ports:
        parser.error(f"localhost port {open_ports[0]} is already in use. "
                     "Use two free ports or supply both external forwards.")

    target = args.target
    if not target:
        host = os.environ.get("NEXTAGE_HOST")
        if not host:
            parser.error("set NEXTAGE_HOST or specify ssh_target to open an SSH tunnel")
        target = f"nxouser@{host}"

    ssh_command = [
        "ssh", "-N", "-o", "ExitOnForwardFailure=yes",
        "-o", "ConnectTimeout=8", "-o", "ServerAliveInterval=15",
        "-o", "ServerAliveCountMax=2", "-o", "ClearAllForwardings=no",
        "-S", "none", "-o", "ForkAfterAuthentication=no",
    ]
    if args.known_hosts:
        ssh_command += ["-o", f"UserKnownHostsFile={args.known_hosts}"]
    for local_port, remote_port in zip(ports, (15005, 2810)):
        ssh_command += ["-L", f"127.0.0.1:{local_port}:{args.qnx_host}:{remote_port}"]
    ssh_command += ["--", target]

    signal.signal(signal.SIGTERM, interrupt)
    ssh = reader = None
    try:
        print(f"Opening NEXTAGE tunnel through {target}", flush=True)
        # OpenSSH reads authentication prompts from the terminal running ros2 launch.
        ssh = subprocess.Popen(ssh_command)
        deadline = time.monotonic() + 60
        while True:
            if ssh.poll() is not None:
                raise RuntimeError(f"SSH exited with status {ssh.returncode}")
            if all(port_open(port) for port in ports):
                break
            if time.monotonic() >= deadline:
                raise RuntimeError("Timed out waiting for SSH authentication and local forwards")
            time.sleep(0.1)

        print(f"NEXTAGE tunnel ready on localhost ports {ports[0]} and {ports[1]}", flush=True)
        reader = subprocess.Popen(reader_command)
        while reader.poll() is None and ssh.poll() is None:
            time.sleep(0.2)
        if reader.returncode is not None:
            return reader.returncode
        raise RuntimeError(f"SSH tunnel stopped with status {ssh.returncode}")
    except KeyboardInterrupt:
        return 0
    except (OSError, RuntimeError) as error:
        print(f"NEXTAGE tunnel: {error}", file=sys.stderr, flush=True)
        return 1
    finally:
        stop(reader)
        stop(ssh)


if __name__ == "__main__":
    sys.exit(main())
