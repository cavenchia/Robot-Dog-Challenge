"""A small client for the course VLM gateway (Lab 6): one image + one prompt -> the answer text.

The gateway (booklet, Lab 6): http://192.168.10.141:8000 on RI_network only, POST /analyze
(checked 2026-11-20: /query is a 404), group id 'group14_a141' (plain 'group14' gets 422
invalid_group), images within 1024x768 (else HTTP 413), one query at a time
per group, ~3-4 s. The reply is JSON: success, group_id, request_id, result (a string),
processing_time_s.

The request format below (multipart: group_id, prompt, image as JPEG) was checked against the
gateway on 2026-11-20: answers 'yes'/'no' in 1.2-2.6 s. A 429 group_busy (another query of the
group running) is retried until the timeout. Any failure returns None, so a caller falls
back to what it would do without the VLM.
"""

import json
import threading
import time
import urllib.error
import urllib.request
import uuid

FIELD_GROUP = 'group_id'
FIELD_PROMPT = 'prompt'
FIELD_IMAGE = 'image'
MAX_W, MAX_H = 1024, 768

_one_at_a_time = threading.Lock()     # the gateway serves one query per group at a time


def image_to_jpeg(msg):
    """sensor_msgs/Image -> JPEG bytes within 1024x768, or None (no OpenCV, odd encoding)."""
    try:
        import cv2
        import numpy as np
    except ImportError:
        return None
    enc = msg.encoding.lower()
    ch = {'rgb8': 3, 'bgr8': 3, 'rgba8': 4, 'bgra8': 4, 'mono8': 1}.get(enc)
    if ch is None:
        return None
    a = np.frombuffer(bytes(msg.data), dtype=np.uint8)
    a = a.reshape(msg.height, msg.step)[:, :msg.width * ch].reshape(msg.height, msg.width, ch)
    if enc == 'rgb8':
        a = cv2.cvtColor(a, cv2.COLOR_RGB2BGR)
    elif enc == 'rgba8':
        a = cv2.cvtColor(a, cv2.COLOR_RGBA2BGR)
    elif enc == 'bgra8':
        a = cv2.cvtColor(a, cv2.COLOR_BGRA2BGR)
    s = min(1.0, MAX_W / msg.width, MAX_H / msg.height)
    if s < 1.0:
        a = cv2.resize(a, (int(msg.width * s), int(msg.height * s)))
    ok, buf = cv2.imencode('.jpg', a, [cv2.IMWRITE_JPEG_QUALITY, 85])
    return buf.tobytes() if ok else None


def _multipart(fields, jpeg):
    b = uuid.uuid4().hex
    out = []
    for k, v in fields.items():
        out += [f'--{b}\r\nContent-Disposition: form-data; name="{k}"\r\n\r\n{v}\r\n'.encode()]
    out += [f'--{b}\r\nContent-Disposition: form-data; name="{FIELD_IMAGE}"; '
            f'filename="view.jpg"\r\nContent-Type: image/jpeg\r\n\r\n'.encode(), jpeg,
            f'\r\n--{b}--\r\n'.encode()]
    return b''.join(out), f'multipart/form-data; boundary={b}'


def ask(url, group, prompt, image_msg=None, jpeg=None, timeout=8.0, log=None):
    """The VLM's answer (the reply's 'result' string), or None on any failure or timeout."""
    if jpeg is None and image_msg is not None:
        jpeg = image_to_jpeg(image_msg)
    if jpeg is None:
        return None
    t0 = time.monotonic()
    if not _one_at_a_time.acquire(timeout=timeout):
        return None
    try:
        body, ctype = _multipart({FIELD_GROUP: group, FIELD_PROMPT: prompt}, jpeg)
        while True:
            req = urllib.request.Request(url, data=body, headers={'Content-Type': ctype})
            left = max(0.5, timeout - (time.monotonic() - t0))
            try:
                with urllib.request.urlopen(req, timeout=left) as r:
                    rep = json.loads(r.read().decode('utf-8', 'replace'))
                break
            except urllib.error.HTTPError as e:
                # 429 group_busy: another query of the group (SCENE, a teammate's laptop) is
                # running; the lock above only covers this process. Retry while time is left.
                if e.code != 429 or time.monotonic() - t0 + 0.5 > timeout:
                    raise
                time.sleep(0.5)
        if not rep.get('success', True):
            raise RuntimeError(rep.get('error'))
        return rep.get('result')
    except Exception as e:             # unreachable, 4xx/5xx, timeout, bad JSON
        if log is not None:
            log.warn(f'VLM query failed after {time.monotonic() - t0:.1f} s: {e!r}')
        return None
    finally:
        _one_at_a_time.release()


def yes_no(text):
    """'yes' -> True, 'no' -> False, anything else -> None. Accepts JSON {"answer": ...}."""
    if text is None:
        return None
    t = text.strip()
    try:
        d = json.loads(t)
        if isinstance(d, dict):
            t = str(d.get('answer', d.get('curtain', '')))
    except ValueError:
        pass
    t = t.strip().strip('."\'').lower()
    if t.startswith('yes') or t == 'true':
        return True
    if t.startswith('no') or t == 'false':
        return False
    return None
