import pytest

from lite3_navigation.dds_eth0 import PROFILE, pick_address

VC = [('lo', '127.0.0.1'), ('eth0', '192.168.1.84'), ('eth1', '192.168.10.84')]


def test_auto_picks_the_dog_subnet():
    assert pick_address('auto', VC) == ('eth0', '192.168.1.84')


def test_subnet_or_address_spec():
    assert pick_address('192.168.10.0/24', VC) == ('eth1', '192.168.10.84')
    assert pick_address('192.168.1.84', VC) == ('eth0', '192.168.1.84')


def test_none_or_two_in_the_subnet_fail():
    with pytest.raises(ValueError):
        pick_address('auto', [('lo', '127.0.0.1'), ('eth1', '192.168.10.84')])
    with pytest.raises(ValueError):
        pick_address('auto', VC + [('eth2', '192.168.1.90')])


def test_profile_whitelists_only_that_address():
    xml = PROFILE.format(iface='eth0', addr='192.168.1.84')
    assert '<address>192.168.1.84</address>' in xml and '192.168.10' not in xml
    assert '<useBuiltinTransports>false</useBuiltinTransports>' in xml
    assert '4194304' in xml
