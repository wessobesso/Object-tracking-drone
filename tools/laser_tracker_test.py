#!/usr/bin/env python3
"""Appearance-first laser tracker selection (mirrors custom_detection.cpp)."""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import List, Optional, Tuple

from laser_reflection_test import (
    Config,
    Detection,
    Point,
    Rect,
    laser_appearance_score,
    run_frame,
    blank,
    put_disk,
    put_chroma_ring,
    WHITE565,
    assert_true,
)

ASSOC_GATE = 28.0
REACQ_GATE = 90.0
DOMINATE = 1.5


@dataclass
class Cand:
    det: Detection
    label: str = ""


def select_laser_candidate(
    cands: List[Cand],
    prev: Optional[Tuple[float, float]],
    outer_gate: float,
    near_gate: float,
) -> Tuple[int, float, bool]:
    """Returns (index, dist, appearance_upgrade)."""
    if not cands:
        return -1, 0.0, False

    best_app_i = -1
    best_app = -1.0
    best_app_dist = 0.0
    best_near_i = -1
    best_near_app = -1.0
    best_near_dist = 0.0

    for i, c in enumerate(cands):
        d = c.det
        if not d.found:
            continue
        dist = 0.0
        if prev is not None:
            dist = math.hypot(d.center.x - prev[0], d.center.y - prev[1])
            if outer_gate > 0 and dist > outer_gate:
                continue
        app = laser_appearance_score(d)
        if app > best_app or (app == best_app and dist < best_app_dist):
            best_app, best_app_i, best_app_dist = app, i, dist
        if prev is not None and near_gate > 0 and dist <= near_gate:
            if app > best_near_app or (app == best_near_app and dist < best_near_dist):
                best_near_app, best_near_i, best_near_dist = app, i, dist

    if best_app_i < 0:
        return -1, 0.0, False
    if prev is None or best_near_i < 0:
        return best_app_i, best_app_dist, prev is not None
    if best_app >= best_near_app * DOMINATE and best_app_i != best_near_i:
        return best_app_i, best_app_dist, True
    return best_near_i, best_near_dist, False


def make_det(x: int, y: int, area: int, peak: int = 255, dens: int = 50,
             chroma: int = 0) -> Detection:
    side = max(1, int(math.sqrt(area)))
    return Detection(
        True,
        Rect(x - side // 2, y - side // 2, side, side),
        Point(x, y),
        area,
        peak,
        peak,
        chroma,
        dens,
        0,
    )


def test_locked_on_reflection_switches_to_stronger_near() -> None:
    # Tracker locked on a weak near blob; laser much stronger (synthetic areas
    # are already past the detector min-area floor).
    refl = Cand(make_det(100, 80, 12, chroma=0), "refl")
    laser = Cand(make_det(110, 90, 58, dens=34, chroma=32), "laser")
    prev = (100.0, 80.0)
    i, dist, upgrade = select_laser_candidate(
        [refl, laser], prev, REACQ_GATE, ASSOC_GATE
    )
    assert_true(i == 1, f"expected laser, got {i} ({cands_label(i, [refl, laser])})")
    assert_true(upgrade or laser_appearance_score(laser.det) >
                laser_appearance_score(refl.det), "laser should dominate")


def cands_label(i: int, cands: List[Cand]) -> str:
    return cands[i].label if 0 <= i < len(cands) else "?"


def test_stronger_outside_near_gate_inside_reacq() -> None:
    refl = Cand(make_det(100, 80, 12), "refl")
    # ~40 px away: outside 28, inside 90
    laser = Cand(make_det(100, 120, 58, dens=34, chroma=32), "laser")
    prev = (100.0, 80.0)
    i, dist, upgrade = select_laser_candidate(
        [refl, laser], prev, REACQ_GATE, ASSOC_GATE
    )
    assert_true(i == 1, f"far stronger laser must win, got {cands_label(i, [refl, laser])}")
    assert_true(upgrade, "should flag appearance upgrade")
    assert_true(dist > ASSOC_GATE, f"expected outside near gate, dist={dist}")


def test_similar_quality_prefers_near_no_chatter() -> None:
    a = Cand(make_det(100, 80, 40, dens=40, chroma=10), "a")
    b = Cand(make_det(130, 85, 42, dens=40, chroma=10), "b")  # similar, farther
    prev = (100.0, 80.0)
    picks = []
    for _ in range(5):
        i, _, up = select_laser_candidate([a, b], prev, REACQ_GATE, ASSOC_GATE)
        picks.append(i)
        assert_true(not up, "similar quality should not upgrade")
    assert_true(all(p == 0 for p in picks), f"chatter/switch: {picks}")


def test_frame_pipeline_reflection_lock_scenario() -> None:
    """End-to-end: tiny reflection is area-rejected; only the lower laser remains."""
    f = blank()
    put_disk(f, 102, 83, 1, WHITE565)
    put_disk(f, 100, 105, 5, WHITE565)
    put_chroma_ring(f, 100, 105, 5)
    best, cands, _ = run_frame(f, Config())
    assert_true(best.found and len(cands) >= 1, "need candidates")
    assert_true(all(c.center.y >= 95 for c in cands),
                f"reflection must not reach tracker: {[(c.area, c.center) for c in cands]}")
    cand_list = [Cand(c) for c in cands]
    # Prior lock was on the reflection locus; only the laser cand exists now.
    prev = (102.0, 83.0)
    i, dist, upgrade = select_laser_candidate(
        cand_list, prev, REACQ_GATE, ASSOC_GATE
    )
    assert_true(i >= 0, "expected a pick")
    picked = cand_list[i].det
    assert_true(
        picked.center.y >= 95,
        f"tracker selection stayed on reflection: {picked.center} upgrade={upgrade}",
    )


def main() -> int:
    tests = [
        test_locked_on_reflection_switches_to_stronger_near,
        test_stronger_outside_near_gate_inside_reacq,
        test_similar_quality_prefers_near_no_chatter,
        test_frame_pipeline_reflection_lock_scenario,
    ]
    fails = 0
    for t in tests:
        try:
            t()
            print(f"PASS {t.__name__}")
        except AssertionError as e:
            fails += 1
            print(f"FAIL {t.__name__}: {e}")
    if fails:
        print(f"{fails} laser tracker tests failed")
        return 1
    print(f"All {len(tests)} laser tracker tests passed")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
