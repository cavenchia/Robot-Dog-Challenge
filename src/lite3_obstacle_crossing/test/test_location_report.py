from lite3_obstacle_crossing.location_report import FORMAT_VERSION, make_report, to_text


def test_report_fields_and_text():
    r = make_report('group14', 'qr_code', 'QR-2', 3.96, 5.5, 120.44, cell_size=1.0)
    assert r['format'] == FORMAT_VERSION
    assert r['item'] == 'qr_code' and r['name'] == 'QR-2'
    assert r['cell'] == [4, 6] and r['t'] == 120.4
    assert make_report('g', 'room_kitchen', 'Room-1', 0, 0, 0)['item'] == 'room'
    assert to_text(r).startswith('LOCATION REPORT | group14 | qr_code | QR-2 | x=3.96 m')
