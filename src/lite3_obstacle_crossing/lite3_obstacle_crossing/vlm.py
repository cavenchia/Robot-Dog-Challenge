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

If the path or field names ever change (404/405/422), ask() reads <server>/openapi.json once and,
if it lists a POST endpoint taking an image file, uses that path and those field names from then
on (discover()).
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


def jpeg_size(jpeg):
    """(width, height) from a JPEG's SOF header, or None."""
    i = 2
    while i + 9 < len(jpeg):
        if jpeg[i] != 0xFF:
            return None
        m = jpeg[i + 1]
        if m in (0xC0, 0xC1, 0xC2):
            return (jpeg[i + 7] << 8) + jpeg[i + 8], (jpeg[i + 5] << 8) + jpeg[i + 6]
        i += 2 + (jpeg[i + 2] << 8) + jpeg[i + 3]
    return None


def image_to_jpeg(msg):
    """sensor_msgs/Image or CompressedImage -> JPEG bytes within 1024x768, or None (no OpenCV,
    odd encoding)."""
    if hasattr(msg, 'format') and not hasattr(msg, 'encoding'):      # CompressedImage
        data = bytes(msg.data)
        size = jpeg_size(data) if 'jpeg' in msg.format.lower() or 'jpg' in msg.format.lower() \
            else None
        if size and size[0] <= MAX_W and size[1] <= MAX_H:
            return data                       # already a small enough JPEG: send as it is
        try:
            import cv2
            import numpy as np
        except ImportError:
            return None
        a = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
        return bgr_to_jpeg(a) if a is not None else None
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
    return bgr_to_jpeg(a)


def bgr_to_jpeg(a):
    import cv2
    h, w = a.shape[:2]
    s = min(1.0, MAX_W / w, MAX_H / h)
    if s < 1.0:
        a = cv2.resize(a, (int(w * s), int(h * s)), interpolation=cv2.INTER_AREA)
    ok, buf = cv2.imencode('.jpg', a, [cv2.IMWRITE_JPEG_QUALITY, 85])
    return buf.tobytes() if ok else None


_found = {}                           # base url -> (url, group, prompt, image) or None


def discover(url, timeout=2.0):
    """The gateway's real query endpoint and form fields from its FastAPI /openapi.json:
    (url, group_field, prompt_field, image_field), or None (keep the guesses)."""
    from urllib.parse import urlsplit
    base = '{0.scheme}://{0.netloc}'.format(urlsplit(url))
    if base in _found:
        return _found[base]
    _found[base] = None
    try:
        with urllib.request.urlopen(base + '/openapi.json', timeout=timeout) as r:
            spec = json.loads(r.read().decode('utf-8', 'replace'))
    except Exception:
        return None
    schemas = spec.get('components', {}).get('schemas', {})
    for path, ops in spec.get('paths', {}).items():
        post = ops.get('post') if isinstance(ops, dict) else None
        if not post:
            continue
        content = post.get('requestBody', {}).get('content', {})
        form = content.get('multipart/form-data', {}).get('schema', {})
        if '$ref' in form:
            form = schemas.get(form['$ref'].split('/')[-1], {})
        props = form.get('properties', {})
        img = next((k for k, v in props.items() if v.get('format') == 'binary' or
                    'contentMediaType' in v), None)
        if not img:
            continue
        grp = next((k for k in props if 'group' in k.lower()), FIELD_GROUP)
        prm = next((k for k in props if 'prompt' in k.lower() or 'question' in k.lower() or
                    k.lower() in ('text', 'query')), FIELD_PROMPT)
        _found[base] = (base + path, grp, prm, img)
        return _found[base]
    return None


def health(url, timeout=2.0):
    """The gateway's /health JSON, or None."""
    from urllib.parse import urlsplit
    base = '{0.scheme}://{0.netloc}'.format(urlsplit(url))
    try:
        with urllib.request.urlopen(base + '/health', timeout=timeout) as r:
            return json.loads(r.read().decode('utf-8', 'replace'))
    except Exception:
        return None


def _base(url):
    from urllib.parse import urlsplit
    return '{0.scheme}://{0.netloc}'.format(urlsplit(url))


def _post(f, group, prompt, jpeg, timeout):
    body, ctype = _multipart({f[1]: group, f[2]: prompt}, jpeg, f[3])
    req = urllib.request.Request(f[0], data=body, headers={'Content-Type': ctype})
    with urllib.request.urlopen(req, timeout=timeout) as r:
        return json.loads(r.read().decode('utf-8', 'replace'))


def _multipart(fields, jpeg, image_field=None):
    b = uuid.uuid4().hex
    out = []
    for k, v in fields.items():
        out += [f'--{b}\r\nContent-Disposition: form-data; name="{k}"\r\n\r\n{v}\r\n'.encode()]
    out += [f'--{b}\r\nContent-Disposition: form-data; name="{image_field or FIELD_IMAGE}"; '
            f'filename="view.jpg"\r\nContent-Type: image/jpeg\r\n\r\n'.encode(), jpeg,
            f'\r\n--{b}--\r\n'.encode()]
    return b''.join(out), f'multipart/form-data; boundary={b}'


def ask(url, group, prompt, image_msg=None, jpeg=None, timeout=8.0, log=None):
    """The VLM's answer (the reply's 'result' string), or None on any failure or timeout."""
    if jpeg is None and image_msg is not None:
        jpeg = image_to_jpeg(image_msg)
    if jpeg is None:
        if log is not None:
            log.warn('VLM: no answer: the image could not be made into a JPEG')
        return None
    t0 = time.monotonic()
    if not _one_at_a_time.acquire(timeout=timeout):
        if log is not None:
            log.warn(f'VLM: no answer: another query of this process held the gateway for '
                     f'{timeout:.1f} s')
        return None
    busy = 0
    try:
        f = _found.get(_base(url)) or (url, FIELD_GROUP, FIELD_PROMPT, FIELD_IMAGE)
        while True:
            left = max(0.5, timeout - (time.monotonic() - t0))
            try:
                rep = _post(f, group, prompt, jpeg, left)
                break
            except urllib.error.HTTPError as e:
                # 429 group_busy: another query of the group (SCENE, a teammate's laptop) is
                # running; the lock above only covers this process. Retry while time is left.
                # Wait as the gateway says (Retry-After), else 0.5 s, then 1 s: it also limits the
                # query rate (~1 per 2.5 s, 26 Nov), so fast retries only collect more 429s.
                if e.code == 429:
                    busy += 1
                    try:
                        wait = float(e.headers.get('retry-after')) if e.headers else 0.0
                    except (TypeError, ValueError):
                        wait = 0.0
                    wait = max(wait, 0.5 if busy == 1 else 1.0)
                    if time.monotonic() - t0 + wait <= timeout:
                        time.sleep(wait)
                        continue
                # wrong path or field names (404/405/422): ask the server's /openapi.json once
                if e.code not in (404, 405, 422) or _base(url) in _found:
                    raise
                found = discover(url)
                if found is None:
                    raise
                if log is not None:
                    log.warn(f'VLM: using {found[0]} with fields {found[1:]} (from /openapi.json)')
                f = found
        if not rep.get('success', True):
            raise RuntimeError(rep.get('error'))
        return rep.get('result')
    except Exception as e:             # unreachable, 4xx/5xx, timeout, bad JSON
        if log is not None:
            log.warn(f'VLM query failed after {time.monotonic() - t0:.1f} s'
                     f'{f" ({busy} x 429 busy first)" if busy else ""}: {describe(e)}')
        return None
    finally:
        _one_at_a_time.release()


def describe(e):
    """An error for the log: the HTTP status, Retry-After and the start of the reply body."""
    if isinstance(e, urllib.error.HTTPError):
        try:
            body = e.read()[:160].decode('utf-8', 'replace').replace('\n', ' ')
        except Exception:
            body = ''
        ra = e.headers.get('retry-after') if e.headers else None
        return f'HTTP {e.code}{f" retry-after {ra}" if ra else ""} {body!r}'
    if isinstance(e, urllib.error.URLError):
        return f'unreachable: {e.reason!r}'
    return repr(e)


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


def parse_json(text):
    """The first JSON object in a VLM answer (it may come wrapped in ```json fences or prose),
    or None."""
    if not text:
        return None
    t = str(text)
    i = t.find('{')
    while i >= 0:
        depth = 0
        for j in range(i, len(t)):
            depth += {'{': 1, '}': -1}.get(t[j], 0)
            if depth == 0:
                try:
                    d = json.loads(t[i:j + 1])
                    if isinstance(d, dict):
                        return d
                except ValueError:
                    pass
                break
        i = t.find('{', i + 1)
    return None


def to_bgr(msg):
    """sensor_msgs/Image or CompressedImage -> BGR numpy image, or None."""
    try:
        import cv2
        import numpy as np
    except ImportError:
        return None
    if hasattr(msg, 'format') and not hasattr(msg, 'encoding'):
        return cv2.imdecode(np.frombuffer(bytes(msg.data), np.uint8), cv2.IMREAD_COLOR)
    enc = msg.encoding.lower()
    ch = {'rgb8': 3, 'bgr8': 3, 'rgba8': 4, 'bgra8': 4, 'mono8': 1}.get(enc)
    if ch is None:
        return None
    a = np.frombuffer(bytes(msg.data), dtype=np.uint8)
    a = a.reshape(msg.height, msg.step)[:, :msg.width * ch].reshape(msg.height, msg.width, ch)
    conv = {'rgb8': cv2.COLOR_RGB2BGR, 'rgba8': cv2.COLOR_RGBA2BGR, 'bgra8': cv2.COLOR_BGRA2BGR,
            'mono8': cv2.COLOR_GRAY2BGR}.get(enc)
    return cv2.cvtColor(a, conv) if conv is not None else a
