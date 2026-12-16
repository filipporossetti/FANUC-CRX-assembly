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


def interpret(dets, expected=None, min_fit=0.35, distractor_cost=1.2):
    """dets: list of {"cls", "conf", ...}. Returns dict with scene, assignment, fit, message."""
    results = []
    for name, parts in SCENES.items():
        if len(dets) < len(parts):
            continue
        best = None
        for idx in permutations(range(len(dets)), len(parts)):
            logp = sum(math.log(probs(dets[i])[p]) for i, p in zip(idx, parts))
            # unassigned detections count as distractors; a confident part detection is an unlikely
            # distractor (a ring seen at 0.86 must not be dropped to explain the scene as base_ring)
            score = logp - sum(max(distractor_cost, -math.log(max(1e-3, 1 - dets[j].get("conf", 0.6))))
                               for j in range(len(dets)) if j not in idx)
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
