"""The SCENE hook (docs/SCENE_FUNCTION.md): the default reads nothing, the view gives the
latest image and runs one background job at a time."""
import threading
import time
from types import SimpleNamespace

from lite3_obstacle_crossing.scene import SCENE, SceneView


class FakeRunner:
    def __init__(self):
        self.scene_image = (time.monotonic(), 'IMG')

    def get_logger(self):
        return SimpleNamespace(info=print, warn=print, error=print)


def view():
    return SceneView(FakeRunner(), {'id': 3, 'name': 'QR-2', 'type': 'qr_code'}, 1.0, 2.0, 50.0)


def test_default_scene_reads_nothing():
    assert SCENE(view()) is None


def test_image_and_age():
    v = view()
    assert v.image() == 'IMG' and v.kind() == 'qr_code' and v.name() == 'QR-2'
    v.runner.scene_image = (time.monotonic() - 5.0, 'OLD')
    assert v.image() is None


def test_one_background_job_at_a_time():
    v, go, done = view(), threading.Event(), threading.Event()

    def job():
        go.wait(2.0)
        done.set()
    assert v.in_background(job)
    assert not v.in_background(job)          # still busy
    go.set()
    assert done.wait(2.0)
    time.sleep(0.05)
    assert v.in_background(lambda: None)     # free again
