"""STAIRS_CHECK: a VLM photo check of a borderline stairs track (caven 26 Nov: "yes sure. also have
many more 'or' statements, such as shiny metallic surface, look like drain covers, cross patterns").

Asked once per track, standing squared up at the line-up spot, only for a track 0.40 m+ tall that
the shape rule (crossing_manager.stairs_shaped_step) does NOT already call stairs. A clear shape
fit is never asked, so a VLM "no" can never stop it (missing the real stairs costs 20 points).

  yes   -> crossed with the stairs plan, and the result says stairs-shaped (the mission's stairs
           credit test runs on it)
  no    -> asked once more; two "no"s on a track the detector typed 'stairs' give it up
           (NOT_PASSABLE); any other type crosses as before
  None  -> as before (no image, no answer in time)

Same VLM, image and timeout as CURTAIN_CHECK (curtain.py). Runs only with curtain_check 'vlm'
(the real dog); LITE3_STAIRS_CHECK=false turns it off.
"""

import time

PROMPT = ('You are the camera of a legged robot in an indoor obstacle course. Directly ahead, '
          'about one metre away, is there a set of stairs or steps to climb? Answer yes if you '
          'see ANY of these: steps or a staircase; a raised unit with a shiny metallic or '
          'aluminium surface; chequer, diamond or tread plate that looks like a drain cover or '
          'a metal grating; a cross, diagonal or criss-cross pattern on flat treads; metal '
          'handrails or a railing frame beside raised treads. Answer no if it is only a wall, '
          'a wooden or plastic floor tile, foam blocks, a curtain or open floor. Answer with '
          'one word: yes or no.')


def ask(view, prompt=PROMPT):
    from .vlm import yes_no
    t0 = time.monotonic()
    ans = view.ask_vlm(prompt=prompt)
    v = yes_no(ans)
    view.log.info(f'STAIRS_CHECK: VLM said {ans!r} -> {v} in {time.monotonic() - t0:.1f} s')
    return v


def STAIRS_CHECK(view):
    """True / False / None. A "no" is asked once more; "no" then "yes" counts as can't tell."""
    v = ask(view)
    if v is False:
        view.log.info('STAIRS_CHECK: "no": asking once more')
        v2 = ask(view)
        return False if v2 is False else None
    return v
