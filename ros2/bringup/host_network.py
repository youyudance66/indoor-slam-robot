"""Deployment addresses and Windows-to-WSL Agent discovery."""
from ipaddress import IPv4Address, IPv4Interface
import json
import subprocess

from check_live import WSL

HOST, ROBOT = '10.94.16.10', '10.94.16.96'


def wsl_agent_address():
    """Use the current Windows–WSL internal subnet, independent of the robot hotspot."""
    rows = subprocess.check_output([
        'powershell.exe', '-NoProfile', '-NonInteractive', '-Command',
        "Get-NetIPAddress -AddressFamily IPv4 -InterfaceAlias 'vEthernet (WSL)' -ErrorAction Stop | "
        "ForEach-Object { '{0}/{1}' -f $_.IPAddress, $_.PrefixLength }",
    ], text=True, timeout=12)
    hosts = {IPv4Interface(row.strip()) for row in rows.splitlines() if row.strip()}
    interfaces = json.loads(subprocess.check_output([*WSL, 'ip', '-j', '-4', 'address', 'show', 'up'], timeout=12))
    subnets = [host.network for host in hosts if not host.ip.is_link_local and not host.ip.is_loopback]
    own_ips = {host.ip for host in hosts}
    candidates = {IPv4Address(addr['local']) for iface in interfaces for addr in iface.get('addr_info', ())
                  if addr['scope'] == 'global'}
    matching = [address for address in candidates - own_ips if any(address in subnet for subnet in subnets)]
    if len(matching) != 1:
        raise RuntimeError('Could not identify one WSL Agent IPv4 on the Windows internal WSL subnet')
    return str(matching[0])
