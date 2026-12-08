#!/usr/bin/env python3
"""SSH ProxyCommand that finds the robot's Jetson on whichever link is up: Ethernet or Wi-Fi.

It tries every known way to reach the Jetson at once, keeps the best one that answers (direct Ethernet
first), and relays the SSH session over it. One SSH alias then works with the cable plugged in, on the
laptop's hotspot, on the robot's own hotspot, or both. In ~/.ssh/config:

    Host larc-jetson
        HostName orin-desktop
        User larc
        HostKeyAlias larc-jetson
        ProxyCommand python C:/path/to/LARC_OPEN_2026_ROS2/tools/jetson_proxy.py %p

HostKeyAlias keeps one host key entry whichever address is used. Diagnose with:

    python tools/jetson_proxy.py --probe

Only the standard library is needed (Windows, Linux, macOS).
"""
import os
import re
import socket
import subprocess
import sys
import threading
import time

# The Jetson this robot carries (orin-desktop, see docs/DEPLOY.md). Ranks: lower wins when several answer.
ETH_LINK_LOCAL = "fe80::8a6d:a908:ade2:46b4"  # direct cable, no DHCP: IPv6 link-local only
MACS = {"48:b0:2d:ec:0e:dd", "b4:8c:9d:1c:60:bb"}  # Ethernet, Wi-Fi (wlP1p1s0)
NAMES = ["orin-desktop.local", "orin-desktop"]  # mDNS (avahi), then DNS / MagicDNS
ADDRESSES = ["192.168.137.171", "10.42.0.1"]  # laptop hotspot lease, robot hotspot (larc-ap)
EXTRA = os.environ.get("LARC_JETSON_ADDRS", "").split()  # extra hosts/IPs to try, lowest priority

CONNECT_TIMEOUT = 3.0  # per attempt
DEADLINE = 5.0  # give up after this long overall
GRACE = 0.3  # once something answers, wait this long for a better-ranked link


def neighbor_ips():
    """IPv4/IPv6 addresses the OS has already seen with one of the Jetson's MACs."""
    cmds = [["arp", "-a"]] if os.name == "nt" else [["ip", "neigh"], ["arp", "-an"]]
    for cmd in cmds:
        try:
            out = subprocess.run(cmd, capture_output=True, text=True, timeout=2).stdout
        except (OSError, subprocess.SubprocessError):
            continue
        ips = []
        for line in out.splitlines():
            if not any(m in line.lower().replace("-", ":") for m in MACS):
                continue
            m = re.search(r"\b\d{1,3}(?:\.\d{1,3}){3}\b", line)
            if m:
                ips.append(m.group(0))
        return ips
    return []


def candidates(port):
    """(rank, label, sockaddr-or-host) in preference order."""
    out = []
    try:
        scopes = [i for i, _ in socket.if_nameindex()]
    except (OSError, AttributeError):
        scopes = []
    for idx in scopes:  # interface numbers change (Windows renumbers adapters), so try them all
        out.append((0, f"ethernet {ETH_LINK_LOCAL}%{idx}", (socket.AF_INET6, (ETH_LINK_LOCAL, port, 0, idx))))
    for ip in neighbor_ips():
        out.append((1, f"neighbor {ip}", ip))
    for name in NAMES:
        out.append((2, f"name {name}", name))
    for ip in ADDRESSES:
        out.append((3, f"address {ip}", ip))
    for host in EXTRA:
        out.append((4, f"extra {host}", host))
    return out


def attempt(target, port):
    """Connect to a (family, sockaddr) pair or a hostname. Returns (socket, peer) or raises."""
    if isinstance(target, tuple):
        infos = [(target[0], socket.SOCK_STREAM, 0, "", target[1])]
    else:
        infos = socket.getaddrinfo(target, port, type=socket.SOCK_STREAM)
    err = None
    for family, kind, proto, _, addr in infos:
        s = socket.socket(family, kind, proto)
        s.settimeout(CONNECT_TIMEOUT)
        try:
            s.connect(addr)
            s.settimeout(None)
            return s, addr
        except OSError as e:
            err = e
            s.close()
    raise err or OSError("no address")


def find(port, verbose=False):
    cands = candidates(port)
    lock = threading.Condition()
    results = {}  # index -> (socket, peer) or exception

    def run(i, target):
        try:
            r = attempt(target, port)
        except Exception as e:  # noqa: BLE001 - every failure just rules the candidate out
            r = e
        with lock:
            results[i] = r
            lock.notify_all()

    for i, (_, _, target) in enumerate(cands):
        threading.Thread(target=run, args=(i, target), daemon=True).start()

    start = time.monotonic()
    first_ok = None
    with lock:
        while True:
            now = time.monotonic()
            ok = [i for i, r in results.items() if isinstance(r, tuple)]
            if ok and first_ok is None:
                first_ok = now
            best = min(ok, key=lambda i: cands[i][0]) if ok else None
            # Done when the best possible rank answered, the grace period ran out, everything finished,
            # or the deadline passed.
            pending_better = best is not None and any(
                cands[i][0] < cands[best][0] for i in range(len(cands)) if i not in results)
            if best is not None and (not pending_better or now - first_ok >= GRACE):
                break
            if len(results) == len(cands) or now - start >= DEADLINE:
                break
            lock.wait(0.05)
        snapshot = dict(results)

    if verbose:
        for i, (rank, label, _) in enumerate(cands):
            r = snapshot.get(i)
            state = "ok" if isinstance(r, tuple) else ("timeout" if r is None else type(r).__name__)
            if rank != 0 or state == "ok":  # skip the many dead Ethernet scopes
                print(f"  {'*' if i == best else ' '} {label:45} {state}", file=sys.stderr)
    for i, r in snapshot.items():
        if isinstance(r, tuple) and i != best:
            r[0].close()
    if best is None:
        return None, None
    return snapshot[best][0], cands[best][1]


def relay(sock):
    if os.name == "nt":
        import msvcrt
        msvcrt.setmode(0, os.O_BINARY)
        msvcrt.setmode(1, os.O_BINARY)

    def upstream():
        try:
            while True:
                data = os.read(0, 65536)
                if not data:
                    break
                sock.sendall(data)
        except OSError:
            pass
        try:
            sock.shutdown(socket.SHUT_WR)
        except OSError:
            pass

    threading.Thread(target=upstream, daemon=True).start()
    try:
        while True:
            data = sock.recv(65536)
            if not data:
                break
            view = memoryview(data)
            while view:
                view = view[os.write(1, view):]
    except OSError:
        pass
    os._exit(0)  # the stdin thread may still be blocked in read


def main():
    args = sys.argv[1:]
    probe = "--probe" in args
    args = [a for a in args if a != "--probe"]
    port = int(args[0]) if args else 22
    sock, label = find(port, verbose=probe)
    if sock is None:
        print("larc-jetson: not reachable over Ethernet or Wi-Fi (cable in? Jetson on the hotspot? "
              "try: python tools/jetson_proxy.py --probe)", file=sys.stderr)
        sys.exit(255)
    if probe:
        print(f"larc-jetson: {label}", file=sys.stderr)
        sock.close()
        return
    if os.environ.get("LARC_JETSON_VERBOSE"):
        print(f"larc-jetson via {label}", file=sys.stderr)
    relay(sock)


if __name__ == "__main__":
    main()
