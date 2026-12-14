#!/usr/bin/env python3
"""Run a command while reserving RAM and workspace disk space on Linux."""

import argparse
from contextlib import ExitStack
import math
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import time


GIB = 1024 ** 3
RESERVE_EXIT_CODE = 75


def nonnegative_gib(value):
    result = float(value)
    if not math.isfinite(result) or result < 0:
        raise argparse.ArgumentTypeError("must be a finite, nonnegative GiB value")
    return result


def reserves(workspace):
    with open("/proc/meminfo", encoding="ascii") as memory_file:
        for line in memory_file:
            if line.startswith("MemAvailable:"):
                available_ram = int(line.split()[1]) * 1024
                break
        else:
            raise RuntimeError("/proc/meminfo does not contain MemAvailable")
    return available_ram, shutil.disk_usage(workspace).free


def report(message):
    print("[guard] " + message, file=sys.stderr, flush=True)


def signal_group(process, signum):
    try:
        os.killpg(process.pid, signum)
    except ProcessLookupError:
        # The command/group may have exited between poll() and killpg().
        return False
    return True


def stop_group(process):
    """Stop only the private process group created by this invocation."""
    try:
        for signum, timeout in ((signal.SIGINT, 20), (signal.SIGTERM, 10)):
            if not signal_group(process, signum):
                break
            try:
                process.wait(timeout=timeout)
                break
            except subprocess.TimeoutExpired:
                continue
    finally:
        # A group leader can exit while compiler/subcommand children remain.
        signal_group(process, signal.SIGKILL)
        process.wait()


def command_exit_code(returncode):
    return returncode if returncode >= 0 else 128 - returncode


def run_guarded(args, command):
    requested_signal = None

    def request_stop(signum, _frame):
        nonlocal requested_signal
        if requested_signal is None:
            requested_signal = signum

    previous_handlers = {
        signum: signal.signal(signum, request_stop)
        for signum in (signal.SIGINT, signal.SIGTERM)
    }
    process = None
    completed = False
    try:
        available_ram, disk_free = reserves(args.workspace)
        if available_ram < args.min_ram_gib * GIB or disk_free < args.min_disk_gib * GIB:
            report("Insufficient reserve before start; no process started "
                   "(RAM %.2f GiB, disk %.2f GiB)" %
                   (available_ram / GIB, disk_free / GIB))
            return RESERVE_EXIT_CODE
        with ExitStack() as stack:
            log = stack.enter_context(args.log.open("w")) if args.log else None
            if requested_signal is not None:
                return 128 + requested_signal
            process = subprocess.Popen(
                command, stdout=log, stderr=subprocess.STDOUT,
                start_new_session=True,
            )
            if args.log:
                report("Command output: " + str(args.log))
            last_report = 0.0
            while True:
                if requested_signal is not None:
                    report("Received %s; stopping the command's process group" %
                           signal.Signals(requested_signal).name)
                    return 128 + requested_signal
                result = process.poll()
                if result is not None:
                    completed = True
                    return command_exit_code(result)
                available_ram, disk_free = reserves(args.workspace)
                now = time.monotonic()
                if now - last_report >= 30:
                    report("RAM available %.2f GiB; workspace disk free %.2f GiB" %
                           (available_ram / GIB, disk_free / GIB))
                    last_report = now
                if (available_ram < args.min_ram_gib * GIB or
                        disk_free < args.min_disk_gib * GIB):
                    # Preserve a command's exit status if it has just finished.
                    result = process.poll()
                    if result is not None:
                        completed = True
                        return command_exit_code(result)
                    report("Resource reserve reached; stopping the command's process group")
                    return RESERVE_EXIT_CODE
                time.sleep(2)
    finally:
        try:
            if process is not None and not completed:
                stop_group(process)
        finally:
            for signum, previous in previous_handlers.items():
                signal.signal(signum, previous)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workspace", type=Path, default=Path.cwd(),
                        help="existing directory whose filesystem to monitor (default: cwd)")
    parser.add_argument("--log", type=Path,
                        help="write command stdout/stderr here; parent directory must exist")
    parser.add_argument("--min-ram-gib", type=nonnegative_gib, default=3.0,
                        help="minimum MemAvailable in GiB (default: 3)")
    parser.add_argument("--min-disk-gib", type=nonnegative_gib, default=5.0,
                        help="minimum free space in workspace filesystem, GiB (default: 5)")
    parser.add_argument("command", nargs=argparse.REMAINDER,
                        help="command and arguments, following --")
    args = parser.parse_args()
    command = args.command[1:] if args.command[:1] == ["--"] else args.command
    if not command:
        parser.error("a command is required after --")
    if not args.workspace.is_dir():
        parser.error("--workspace must be an existing directory")
    try:
        return run_guarded(args, command)
    except (OSError, RuntimeError) as exc:
        report(str(exc))
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
