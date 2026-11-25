"""Fast DDS profile that keeps our ROS traffic on the NUC's internal link (robot.launch dds_eth0:=true).

Real dog, 25 Nov (Agnes): the group computer has two addresses, eth0 on the dog subnet
(192.168.1.x, a virtual link inside the NUC, ~10 Gbit/s) and eth1 on RI_network (192.168.10.x,
tops out ~92 Mbit/s). Fast DDS announces both, so the lab's System Computer sends every subscribed
topic twice, once per address, and the RI_network copy overflows and drops IMU packets.

The profile announces and listens only on the dog-subnet address (plus loopback), with the same
4 MB socket buffers and 8 MB shared memory as fastdds_large_buffers.xml. The address is looked up
at launch time, so it works on any group computer that has one address in the dog subnet.
"""

import ipaddress
import os
import subprocess
import tempfile


def local_ipv4():
    """[(interface, address)] of this machine's IPv4 addresses (from `ip -4 -o addr`)."""
    out = subprocess.run(['ip', '-4', '-o', 'addr', 'show'], capture_output=True, text=True,
                         check=False).stdout
    addrs = []
    for line in out.splitlines():
        f = line.split()
        if len(f) >= 4 and f[2] == 'inet':
            addrs.append((f[1], f[3].split('/')[0]))
    return addrs


def pick_address(spec, addrs=None):
    """spec: 'auto' (the one address in 192.168.1.0/24), a subnet 'a.b.c.d/n', or an address.
    Returns (interface, address) or raises ValueError with the addresses it saw."""
    addrs = local_ipv4() if addrs is None else addrs
    spec = (spec or 'auto').strip()
    net = ipaddress.ip_network('192.168.1.0/24' if spec == 'auto' else spec, strict=False)
    hits = [(i, a) for i, a in addrs if ipaddress.ip_address(a) in net]
    if len(hits) != 1:
        raise ValueError(f'dds_eth0: want exactly one local address in {net}, found {hits} '
                         f'(all: {addrs})')
    return hits[0]


PROFILE = """<?xml version="1.0" encoding="UTF-8"?>
<!-- written by lite3_navigation/dds_eth0.py for robot.launch dds_eth0:=true ({iface} {addr}) -->
<profiles xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles">
    <transport_descriptors>
        <transport_descriptor>
            <transport_id>udp_eth0_large</transport_id>
            <type>UDPv4</type>
            <sendBufferSize>4194304</sendBufferSize>
            <receiveBufferSize>4194304</receiveBufferSize>
            <interfaceWhiteList>
                <address>{addr}</address>
                <address>127.0.0.1</address>
            </interfaceWhiteList>
        </transport_descriptor>
        <transport_descriptor>
            <transport_id>shm_8mb</transport_id>
            <type>SHM</type>
            <segment_size>8388608</segment_size>
        </transport_descriptor>
    </transport_descriptors>
    <participant profile_name="lite3_vc_eth0" is_default_profile="true">
        <rtps>
            <userTransports>
                <transport_id>shm_8mb</transport_id>
                <transport_id>udp_eth0_large</transport_id>
            </userTransports>
            <useBuiltinTransports>false</useBuiltinTransports>
        </rtps>
    </participant>
</profiles>
"""


def write_profile(spec='auto'):
    """Write the profile for the picked address; returns (path, interface, address)."""
    iface, addr = pick_address(spec)
    d = os.path.join(os.path.expanduser('~'), '.ros')
    os.makedirs(d, exist_ok=True)
    fd, path = tempfile.mkstemp(prefix='fastdds_eth0_', suffix='.xml', dir=d)
    with os.fdopen(fd, 'w') as f:
        f.write(PROFILE.format(iface=iface, addr=addr))
    return path, iface, addr
