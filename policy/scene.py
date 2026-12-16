"""Scene check: there is exactly one base, one ring and one hexagon, so only three scenes make sense.

    separate   base + ring + hex        (3 objects)  -> next step: put the ring on the base
    base_ring  base_ring + hex          (2 objects)  -> next step: screw the hexagon on
    assembled  assembled                (1 object)   -> nothing to do

Each detection carries a class guess with a confidence (from YOLO, and/or from the part shape).
interpret() tries every valid scene, assigns detections to its parts (best total likelihood,
every part used once, extra detections may be distractors) and returns the best scene, or
"unclear" if no scene fits well enough. The robot only starts on a clear scene.
If the task knows which scene to expect (it just did a step), pass `expected`: a different
answer is reported as a mismatch instead of being trusted.
"""
from itertools import permutations
import math

SCENES = {
    "separate": ["base", "ring", "hex"],
    "base_ring": ["base_ring", "hex"],
    "assembled": ["assembled"],
}
NEXT_STEP = {"separate": "ring onto the base", "base_ring": "hexagon onto the base", "assembled": "nothing, done"}
CLASSES = ["base", "ring", "hex", "base_ring", "assembled"]


def probs(det):
    """Class probabilities of a detection: the top class gets its confidence, the rest share the remainder.
    A detection may also carry a full 'probs' dict (e.g. from shape features)."""
    if "probs" in det:
        return det["probs"]
    c, conf = det["cls"], max(0.05, min(0.99, det.get("conf", 0.6)))
    rest = (1 - conf) / (len(CLASSES) - 1)
    return {k: (conf if k == c else rest) for k in CLASSES}


# From the camera, a base and a base with the ring on it look alike (YOLO mixes them up).
# Let each count, discounted, as evidence for the other; the rest of the scene decides.
LOOKALIKE = {"base": "base_ring", "base_ring": "base"}
LOOKALIKE_W = 0.3


def _part_p(pr, part):
    if "base_ring" not in pr and part in ("base_ring", "assembled"):
        # 3-class model (base, ring, hex): base+ring and assembled are seen as "base";
        # which one it is follows from the rest of the scene (how many parts are on the table)
        return max(1e-3, pr.get("base", 1e-3))
    p = pr.get(part, 1e-3)
    if part in LOOKALIKE:
        p = max(p, LOOKALIKE_W * pr.get(LOOKALIKE[part], 0))
    return max(1e-3, p)


def _drop_cost(d, base_cost):
    """Cost of calling a detection a distractor. A ring or hexagon seen with confidence is a real part:
    explaining it away (e.g. to keep a base read as 'base+ring') costs three times more."""
    conf = d.get("conf", 0.6)
    c = max(base_cost, -math.log(max(1e-3, 1 - conf)))
    if d.get("cls") in ("ring", "hex") and conf >= 0.7:
        c *= 3
    return c


def interpret(dets, expected=None, min_fit=0.35, distractor_cost=1.2):
    """dets: list of {"cls", "conf", ...}. Returns dict with scene, assignment, fit, message."""
    results = []
    for name, parts in SCENES.items():
        if len(dets) < len(parts):
            continue
        best = None
        for idx in permutations(range(len(dets)), len(parts)):
            logp = sum(math.log(_part_p(probs(dets[i]), p)) for i, p in zip(idx, parts))
            # unassigned detections count as distractors; a confident part detection is an unlikely
            # distractor (a ring seen at 0.86 must not be dropped to explain the scene as base_ring)
            score = logp - sum(_drop_cost(dets[j], distractor_cost) for j in range(len(dets)) if j not in idx)
            if best is None or score > best[0]:
                best = (score, idx, logp)
        if best:
            score, idx, logp = best
            fit = math.exp(logp / len(parts))         # mean per-part probability, 0..1
            results.append({"scene": name, "score": score, "fit": fit,
                            "parts": {p: dets[i] for i, p in zip(idx, SCENES[name])},
                            "distractors": [d for j, d in enumerate(dets) if j not in idx]})
    if not results:
        return {"scene": "unclear", "fit": 0.0, "parts": {}, "distractors": dets,
                "message": f"{len(dets)} object(s) seen: not enough for any valid scene. Is a part missing?"}
    results.sort(key=lambda r: -r["score"])
    best = results[0]
    if best["fit"] < min_fit:
        best = dict(best, scene="unclear",
                    message=f"Best guess '{best['scene']}' fits poorly ({best['fit']:.2f}). Check the table.")
    elif expected and best["scene"] != expected:
        best = dict(best, mismatch=True,
                    message=f"Expected '{expected}' after the last step, but the camera sees '{best['scene']}'.")
    else:
        best["message"] = f"Scene: {best['scene']} (fit {best['fit']:.2f}). Next: {NEXT_STEP[best['scene']]}."
    best["alternatives"] = [(r["scene"], round(r["fit"], 2)) for r in results[1:]]
    return best


if __name__ == "__main__":
    # two objects, YOLO unsure about the first one: the scene rule still finds base_ring + hex
    print(interpret([{"cls": "base", "conf": 0.5}, {"cls": "hex", "conf": 0.9}])["message"])
    print(interpret([{"cls": "base", "conf": 0.9}, {"cls": "ring", "conf": 0.8}, {"cls": "hex", "conf": 0.9},
                     {"cls": "ring", "conf": 0.4}])["message"])
    print(interpret([{"cls": "hex", "conf": 0.9}])["message"])
    print(interpret([{"cls": "assembled", "conf": 0.7}], expected="base_ring")["message"])
