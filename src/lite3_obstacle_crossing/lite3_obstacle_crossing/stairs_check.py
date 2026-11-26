"""STAIRS_CHECK: a VLM photo check at the stairs line-up spot.

caven 26 Nov: "yes sure. also have many more 'or' statements, such as shiny metallic surface,
look like drain covers, cross patterns" and (11:48Z) "so anything that is tall is the stairs, but
take a photo to confirm that its stairs, and take a photo to confirm majority of the image is
stairs (metallic shiny) to know that the dog is in front of the stairs".

One question, standing squared up at the line-up spot, answers both: is it the stairs, and do
they fill most of the frame, centred (the dog straight in front of them).

  candidate (typed stairs, or stairs-shaped by size):
    yes, fills       -> climbed as the stairs
    yes, not filling -> squared up once more and asked again, then climbed
    no (twice)       -> not climbed (NOT_PASSABLE): the mission looks for another track
    no answer        -> climbed on its shape, as before
  borderline (0.40 m+ tall, not stairs-shaped): yes -> the stairs plan; otherwise as before

Same VLM, image and timeout as CURTAIN_CHECK (curtain.py). Runs only with curtain_check 'vlm'
(the real dog); LITE3_STAIRS_CHECK=false turns it off.
"""

import time

PROMPT = ('You are the camera of a legged robot in an indoor obstacle course. Look at the '
          'object directly ahead, about one metre away. Is it a set of stairs or steps to '
          'climb? Answer yes if you see ANY of these: steps or a staircase; a raised unit with '
          'a shiny metallic or aluminium surface; chequer, diamond or tread plate that looks '
          'like a drain cover or a metal grating; a cross, diagonal or criss-cross pattern on '
          'flat treads; metal handrails or a railing frame beside raised treads. Answer no if '
          'it is only a wall, a wooden or plastic floor tile, foam blocks, a curtain or open '
          'floor. Also say what fraction of the image the stairs fill (0 to 1) and whether '
          'they are centred in the image. Reply with JSON only: {"stairs": "yes" or "no", '
          '"fraction": number, "centred": "yes" or "no"}')

FILL_MIN = 0.5          # "majority of the image is stairs"


def ask(view, prompt=PROMPT):
    """(is stairs True/False/None, fills True/False/None, fraction or None)."""
    from .vlm import parse_json, yes_no
    t0 = time.monotonic()
    ans = view.ask_vlm(prompt=prompt)
    d = parse_json(ans) or {}
    v = yes_no(str(d['stairs'])) if 'stairs' in d else yes_no(ans)
    frac = None
    try:
        frac = max(0.0, min(1.0, float(d.get('fraction'))))
    except (TypeError, ValueError):
        pass
    cen = yes_no(str(d['centred'])) if 'centred' in d else None
    fills = None if frac is None else (frac >= FILL_MIN and cen is not False)
    view.log.info(f'STAIRS_CHECK: is stairs {fmt(v)}, fills frame {fmt(fills)} '
                  f'({"?" if frac is None else f"{frac:.2f}"}'
                  f'{"" if cen is None else ", centred" if cen else ", off-centre"}) '
                  f'in {time.monotonic() - t0:.1f} s (VLM said {ans!r})')
    return v, fills, frac


def fmt(v):
    return 'yes' if v is True else 'no' if v is False else '?'


def STAIRS_CHECK(view):
    """(True / False / None, fills, fraction). A "no" is asked once more; "no" then "yes"
    counts as can't tell."""
    v, fills, frac = ask(view)
    if v is False:
        view.log.info('STAIRS_CHECK: "no": asking once more')
        v2, fills, frac = ask(view)
        return (False if v2 is False else None), fills, frac
    return v, fills, frac
