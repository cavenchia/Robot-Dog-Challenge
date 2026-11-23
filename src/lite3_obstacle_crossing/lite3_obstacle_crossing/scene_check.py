"""scene_check: one scan by hand, without the mission. Point the dog's camera at a room, survivor,
QR code or hazard sign and run

  ros2 run lite3_obstacle_crossing scene_check                       # mock server on this host
  ros2 run lite3_obstacle_crossing scene_check --server http://192.168.10.141:8000/query
  ros2 run lite3_obstacle_crossing scene_check --report M01          # also POST a task report

It takes the newest camera frame, decodes any QR code on the dog, asks the VLM the same question
the mission's SCENE asks at a scan stop (scene.py PROMPT), times it, prints what the answer
becomes (scene type, label) and saves the frame to scene_check_<time>.jpg. --report Mxx sends the
matching booklet task result to the task-report server (mock or real) and prints its reply.
"""

import argparse
import json
import sys
import time
import urllib.error
import urllib.request


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    if '--ros-args' in argv:
        argv = argv[:argv.index('--ros-args')]
    p = argparse.ArgumentParser(description='one scene scan by hand')
    p.add_argument('--server', default='http://127.0.0.1:8000/query')
    p.add_argument('--group', default='group14_a141')
    p.add_argument('--topic', default='/camera/color/image_raw/compressed')
    p.add_argument('--report', default='', help='M01..M05: also POST that task result')
    p.add_argument('--report-url', default='http://127.0.0.1:8001/task_report')
    p.add_argument('--pos', default='0,0', help='pos for --report, arena metres "x,y"')
    a = p.parse_args(argv)

    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CompressedImage, Image

    from . import scene_vision, vlm
    from .scene import PROMPT, summarize

    print(f'VLM health: {vlm.health(a.server)}')
    found = vlm.discover(a.server)
    print('VLM endpoint: ' + (f'{found[0]} fields {found[1:]}' if found else
                              f'{a.server} (no /openapi.json: using the guessed fields)'))

    rclpy.init()
    node = rclpy.create_node('scene_check')
    got = {}
    typ = CompressedImage if a.topic.endswith('compressed') else Image
    node.create_subscription(typ, a.topic, lambda m: got.setdefault('m', m),
                             qos_profile_sensor_data)
    end = time.monotonic() + 5.0
    while 'm' not in got and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_node()
    rclpy.try_shutdown()
    if 'm' not in got:
        print(f'no image on {a.topic} in 5 s (ros2 topic list | grep camera)')
        return 1
    msg = got['m']
    img = vlm.to_bgr(msg)
    if img is not None:
        import cv2
        name = time.strftime('scene_check_%H%M%S.jpg')
        cv2.imwrite(name, img)
        t0 = time.perf_counter()
        qr = scene_vision.decode_qr(img)
        hz = scene_vision.hazard_signs(img)
        print(f'frame {img.shape[1]}x{img.shape[0]} saved to {name}; on-dog QR '
              f'{[t for t, _ in qr] or "none"}, hazard triangles {len(hz)} '
              f'({1000 * (time.perf_counter() - t0):.0f} ms)')
    t0 = time.monotonic()
    raw = vlm.ask(a.server, a.group, PROMPT, image_msg=msg, timeout=15.0,
                  log=type('L', (), {'warn': staticmethod(print)})())
    dt = time.monotonic() - t0
    if raw is None:
        print(f'VLM: no answer ({dt:.1f} s)')
        return 1
    ans = vlm.parse_json(raw) or {}
    print(f'VLM answer in {dt:.1f} s: {raw}')
    for kind in ('room', 'hazard', 'survivor'):
        print(f'  as a {kind}: content "{summarize(kind, ans)[0]}"')
    if a.report:
        tid = a.report.upper()
        ttype = {'M01': 'object', 'M02': 'hazard', 'M03': 'survivor', 'M04': 'qr',
                 'M05': 'survivor'}[tid]
        objs, hzs = ans.get('objects') or [], ans.get('hazards') or []
        label = (objs[:1] if ttype == 'object' else hzs[:1] if ttype == 'hazard' else [''])
        scene = ans.get('scene_type') if ans.get('scene_type') in (
            'clothes_shop', 'fitness_centre', 'kitchen', 'market', 'workshop', 'clinic',
            'cleaning_room', 'furniture_shop') else ''
        x, y = (float(v) for v in a.pos.split(','))
        r = {'group_id': a.group, 'task_id': tid, 'task_type': ttype,
             'scene_type': '' if ttype == 'qr' else scene, 'label': (label or [''])[0],
             'pos': None if ttype == 'qr' else [x, y],
             'message': (ans.get('qr_text') or (qr[0][0] if img is not None and qr else ''))
             if ttype == 'qr' else ''}
        print(f'task report: {json.dumps(r)}')
        req = urllib.request.Request(a.report_url, data=json.dumps(r).encode(), method='POST',
                                     headers={'Content-Type': 'application/json'})
        try:
            with urllib.request.urlopen(req, timeout=5.0) as resp:
                print(f'server: {resp.read().decode()}')
        except urllib.error.HTTPError as e:
            print(f'server: HTTP {e.code} {e.read().decode()}')
        except Exception as e:
            print(f'server: not reached ({e!r})')
    return 0


if __name__ == '__main__':
    sys.exit(main())
