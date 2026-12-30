"""Record Windows ICMP timings to an on-link gateway, with a pinned source."""
import argparse
import ctypes as c
from contextlib import contextmanager
import csv
from ipaddress import IPv4Address, IPv4Network
import json
from pathlib import Path
import struct
import subprocess
import time

COLUMNS = ('sent_ns', 'returned_ns', 'gateway', 'status', 'rtt_ms')


def gateway_for(source):
    query = (
        "$ErrorActionPreference='Stop'; "
        f"$ip=@(Get-NetIPAddress -AddressFamily IPv4 -IPAddress '{source}' | "
        "Where-Object AddressState -eq 'Preferred'); "
        "if($ip.Count -ne 1) { throw 'Source address is not on exactly one interface' }; "
        "$cfg=Get-NetIPConfiguration -InterfaceIndex $ip[0].InterfaceIndex; "
        "$gws=@($cfg.IPv4DefaultGateway | ForEach-Object NextHop | Select-Object -Unique); "
        "if($gws.Count -ne 1) { throw 'Source interface does not have exactly one IPv4 gateway' }; "
        "[pscustomobject]@{ gateway=$gws[0]; prefix=[int]$ip[0].PrefixLength } | ConvertTo-Json -Compress"
    )
    answer = subprocess.run(['powershell.exe', '-NoProfile', '-NonInteractive', '-Command', query],
                            capture_output=True, check=True, timeout=10)
    route = json.loads(answer.stdout)
    gateway = IPv4Address(route['gateway'])
    if (gateway == source or gateway not in IPv4Network(f"{source}/{route['prefix']}", strict=False)
            or gateway.is_multicast or gateway.is_unspecified):
        raise ValueError('The gateway is not a unicast peer on the source interface')
    return gateway


def wired_source(wifi_source, wifi_gateway):
    # Use a physical Ethernet adapter and its existing route; never change metrics or routes.
    cmd = "$ErrorActionPreference='Stop'; " + r"""
      $up = @(Get-NetAdapter -Physical | Where-Object { $_.Status -eq 'Up' -and $_.NdisPhysicalMedium -eq 14 })
      foreach ($nic in $up) {
        $cfg = Get-NetIPConfiguration -InterfaceIndex $nic.ifIndex
        $gw = @($cfg.IPv4DefaultGateway | ForEach-Object NextHop | Select-Object -Unique)
        $ip = @(Get-NetIPAddress -InterfaceIndex $nic.ifIndex -AddressFamily IPv4 |
                Where-Object { $_.AddressState -eq 'Preferred' -and -not $_.SkipAsSource })
        if ($gw.Count -eq 1 -and $ip.Count -eq 1) {
          [pscustomobject]@{ source = $ip[0].IPAddress; gateway = $gw[0] } | ConvertTo-Json -Compress
        }
      }
    """
    result = subprocess.run(['powershell.exe','-NoProfile','-NonInteractive','-Command',cmd],
                            capture_output=True,check=True,timeout=10)
    candidates = []
    for line in result.stdout.splitlines():
        row = json.loads(line)
        source, gateway = (IPv4Address(row[k]) for k in ('source','gateway'))
        if source not in (wifi_source, wifi_gateway) and gateway not in (wifi_source, wifi_gateway):
            candidates.append((source,gateway))
    if len(candidates) != 1:
        raise ValueError('No unique independent physical Ethernet gateway')
    source, gateway = candidates[0]
    if gateway_for(source) != gateway:
        raise ValueError('Ethernet route changed during discovery')
    return source, gateway


@contextmanager
def echo_from(source, target):
    # Microsoft IP Helper permits an explicit source IPv4 address, including
    # when another interface owns the system default route.
    api = c.WinDLL('iphlpapi.dll', use_last_error=True)
    ptr, u32 = c.c_void_p, c.c_uint32
    api.IcmpCreateFile.argtypes, api.IcmpCreateFile.restype = [], ptr
    api.IcmpCloseHandle.argtypes, api.IcmpCloseHandle.restype = [ptr], c.c_int
    send = api.IcmpSendEcho2Ex
    send.argtypes = [ptr, ptr, ptr, ptr, u32, u32, ptr, c.c_ushort, ptr, ptr, u32, u32]
    send.restype = u32
    handle = api.IcmpCreateFile()
    if not handle or handle == ptr(-1).value:
        raise c.WinError(c.get_last_error())
    src, dst = (int.from_bytes(addr.packed, 'little') for addr in (source, target))
    request = c.create_string_buffer(b'roscar-link-probe')
    reply = c.create_string_buffer(256)

    def sample():
        sent = time.time_ns()
        c.set_last_error(0)
        count = send(handle, None, None, None, src, dst, request, len(request)-1,
                     None, reply, len(reply), 250)
        received = time.time_ns()
        if not count:
            return sent, received, str(target), c.get_last_error() or -1, ''
        address, status, rtt = struct.unpack_from('<III', reply)
        if status == 0 and address != dst:
            return sent, received, str(target), -1, ''
        return sent, received, str(target), status, rtt if status == 0 else ''

    try:
        yield sample
    finally:
        api.IcmpCloseHandle(handle)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', required=True, type=IPv4Address)
    parser.add_argument('--wired-control', action='store_true', help='probe a separate physical Ethernet gateway; --source is the Wi-Fi address')
    parser.add_argument('--out', required=True, type=Path)
    limit = parser.add_mutually_exclusive_group(required=True)
    limit.add_argument('--finish', type=Path)
    limit.add_argument('--seconds', type=int, choices=range(1, 61), metavar='1..60')
    args = parser.parse_args()
    gateway = gateway_for(args.source)
    source = args.source
    if args.wired_control:
        try:
            source, gateway = wired_source(source, gateway)
        except (ValueError, OSError, subprocess.SubprocessError) as exc:
            print(f'Ethernet reference unavailable: {exc}', flush=True)
            return
    deadline = time.monotonic() + args.seconds if args.seconds else float('inf')
    label = 'Ethernet reference' if args.wired_control else 'Hotspot'
    print(f'{label} ICMP: {source} -> {gateway}', flush=True)
    with args.out.open('x', newline='', encoding='ascii', buffering=1) as log, echo_from(source, gateway) as sample:
        writer = csv.writer(log, delimiter='\t')
        writer.writerow(COLUMNS)
        while time.monotonic() < deadline and not (args.finish and args.finish.exists()):
            next_at = time.monotonic() + .12
            writer.writerow(sample())
            time.sleep(max(0, next_at-time.monotonic()))


if __name__ == '__main__':
    main()
