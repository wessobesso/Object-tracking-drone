#!/usr/bin/env python3
"""Smoke test for preview tone LUT (shadow lift, ratio preserve, identity above knee)."""
from __future__ import annotations


def build_lut(knee: int = 140, strength: int = 72) -> list[int]:
    if knee < 1:
        knee = 1
    strength = min(128, max(0, strength))
    lut = [0] * 256
    for v in range(256):
        if strength == 0 or v >= knee:
            lut[v] = v
            continue
        dv = knee - v
        lift = (strength * dv * dv) // (knee * 128)
        out = v + lift
        lut[v] = 255 if out > 255 else out
    return lut


def apply_pixel(r: int, g: int, b: int, lut: list[int]) -> tuple[int, int, int]:
    vmax = max(r, g, b)
    if vmax == 0:
        return r, g, b
    nv = lut[vmax]
    if nv == vmax:
        return r, g, b
    nr = (r * nv + vmax // 2) // vmax
    ng = (g * nv + vmax // 2) // vmax
    nb = (b * nv + vmax // 2) // vmax
    return min(255, nr), min(255, ng), min(255, nb)


def main() -> int:
    lut = build_lut()
    assert lut[200] == 200, "identity above knee"
    assert lut[20] > 20, "shadows lifted"
    assert lut[0] >= 0
    # Ratio preserve: 40,20,10 -> scale by nv/40
    r, g, b = apply_pixel(40, 20, 10, lut)
    assert r >= 40 and g >= 20 and b >= 10
    # Relative order / approx ratios
    assert abs(r / 40 - g / 20) < 0.15
    assert abs(r / 40 - b / 10) < 0.15
    print("PASS tone_lut_test")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
