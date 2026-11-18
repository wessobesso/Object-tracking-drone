#!/usr/bin/env python3
"""Host mirror of laser triangulation height models in green_detection_custom.h."""
from __future__ import annotations

import math

# Project lens model (defaultConfig) — do not invent alternate f/p.
F = 1.40
P = 0.0034
K = 3.0
H = 148  # sample height

# Original (legacy Config values)
B_ORIG = 100.4
PHI_ORIG = 5.14

# Corrected triangulation geometry
B_CORR = 90.0
PHI_CORR = 10.763

# Residual table: raw triangulation → true (identity below first hinge)
RESIDUAL = [
    (500.0, 500.0),
    (520.0, 500.0),
    (660.0, 600.0),
]

# Legacy single-point scale (archived path)
CAL_LEGACY = [(448.0, 300.0)]
LEGACY_SCALE = CAL_LEGACY[0][1] / CAL_LEGACY[0][0]

# Older field points (pre-corrected firmware display)
FIELD_LEGACY = [
    (200.0, 165.0),
    (400.0, 540.0),
    (500.0, 851.0),
]


def assert_true(cond: bool, msg: str) -> None:
    if not cond:
        raise AssertionError(msg)


def laser_distance_mm_original(spot_y: float, height: int = H) -> float:
    y_down = spot_y - (float(height) - 1.0) * 0.5
    tan_theta = y_down * K * P / F
    denom = math.tan(PHI_ORIG * math.pi / 180.0) + tan_theta
    if denom <= 1e-6:
        return float("nan")
    mm = B_ORIG / denom
    if not math.isfinite(mm) or mm <= 0.0 or mm >= 10000.0:
        return float("nan")
    return mm


def laser_distance_mm_corrected_geometry(spot_y: float, height: int = H) -> float:
    y_down = spot_y - (float(height) - 1.0) * 0.5
    tan_theta = y_down * K * P / F
    denom = math.tan(PHI_CORR * math.pi / 180.0) + tan_theta
    if denom <= 1e-6:
        return float("nan")
    mm = B_CORR / denom
    if not math.isfinite(mm) or mm <= 0.0 or mm >= 10000.0:
        return float("nan")
    return mm


def apply_residual(raw_mm: float) -> float:
    if not (raw_mm > 0 and math.isfinite(raw_mm)):
        return float("nan")
    if raw_mm <= RESIDUAL[0][0]:
        return raw_mm
    if raw_mm >= RESIDUAL[-1][0]:
        (r0, t0), (r1, t1) = RESIDUAL[-2], RESIDUAL[-1]
        return t0 + (raw_mm - r0) / (r1 - r0) * (t1 - t0)
    for i in range(len(RESIDUAL) - 1):
        (r0, t0), (r1, t1) = RESIDUAL[i], RESIDUAL[i + 1]
        if r0 <= raw_mm <= r1:
            return t0 + (raw_mm - r0) / (r1 - r0) * (t1 - t0)
    return raw_mm


def laser_distance_mm_corrected(spot_y: float, height: int = H) -> float:
    raw = laser_distance_mm_corrected_geometry(spot_y, height)
    return apply_residual(raw)


def calibrate_legacy(measured_mm: float) -> float:
    m, t = CAL_LEGACY[0]
    return measured_mm * (t / m)


def laser_distance_mm_legacy_scale(spot_y: float, height: int = H) -> float:
    return calibrate_legacy(laser_distance_mm_original(spot_y, height))


def spot_y_for_original_mm(target_mm: float) -> float:
    y0 = (float(H) - 1.0) * 0.5
    tan_need = B_ORIG / target_mm - math.tan(PHI_ORIG * math.pi / 180.0)
    return y0 + tan_need * F / (K * P)


def spot_y_for_corrected_geometry_mm(target_mm: float) -> float:
    y0 = (float(H) - 1.0) * 0.5
    tan_need = B_CORR / target_mm - math.tan(PHI_CORR * math.pi / 180.0)
    return y0 + tan_need * F / (K * P)


def y_down_from_legacy_display(display_mm: float) -> float:
    z_orig = display_mm / LEGACY_SCALE
    return (B_ORIG / z_orig - math.tan(PHI_ORIG * math.pi / 180.0)) / (K * P / F)


def test_original_equation_preserved() -> None:
    y = spot_y_for_original_mm(300.0)
    z = laser_distance_mm_original(y)
    assert_true(abs(z - 300.0) < 0.5, f"original at 300 geometry: {z}")


def test_legacy_scale_still_maps_448_to_300() -> None:
    y = spot_y_for_original_mm(448.0)
    z = laser_distance_mm_legacy_scale(y)
    assert_true(abs(z - 300.0) < 0.5, f"legacy scale 448→300: {z}")


def test_geometry_intact_before_residual() -> None:
    y0 = (float(H) - 1.0) * 0.5
    z_center = B_CORR / math.tan(PHI_CORR * math.pi / 180.0)
    z = laser_distance_mm_corrected_geometry(y0)
    assert_true(abs(z - z_center) < 0.05, f"center Z {z} vs {z_center}")


def test_residual_identity_below_500() -> None:
    for raw in (200.0, 300.0, 400.0, 450.0, 499.0, 500.0):
        out = apply_residual(raw)
        assert_true(abs(out - raw) < 1e-6, f"identity at {raw}: got {out}")


def test_residual_long_range_observations() -> None:
    assert_true(abs(apply_residual(520.0) - 500.0) < 1e-3, "520→500")
    assert_true(abs(apply_residual(660.0) - 600.0) < 1e-3, "660→600")


def test_long_range_physical_observations() -> None:
    """When geometry raw matches the observed bias, residual recovers true Z."""
    cases = [
        (500.0, 520.0),  # actual, observed raw
        (600.0, 660.0),
    ]
    print("Long-range residual correction:")
    for actual, raw in cases:
        y = spot_y_for_corrected_geometry_mm(raw)
        geo = laser_distance_mm_corrected_geometry(y)
        pred = laser_distance_mm_corrected(y)
        err = pred - actual
        print(
            f"  actual={actual:.0f}  raw_obs≈{raw:.0f}  "
            f"geo={geo:.2f}  pred={pred:.2f}  err={err:+.2f}"
        )
        assert_true(abs(geo - raw) < 0.5, f"geometry invert: {geo} vs {raw}")
        assert_true(abs(err) < 1.0, f"residual at {actual}: {err}")


def test_near_range_unchanged_by_residual() -> None:
    """Accurate band: geometry output passes through unchanged."""
    for z_geo in (250.0, 350.0, 400.0, 450.0, 480.0):
        y = spot_y_for_corrected_geometry_mm(z_geo)
        pred = laser_distance_mm_corrected(y)
        assert_true(
            abs(pred - z_geo) < 0.5,
            f"near/mid should stay {z_geo}, got {pred}",
        )


def test_intermediate_400_to_600() -> None:
    """Report mid-band: identity until raw>500, then PWL toward 600."""
    print("Intermediate raw→corrected:")
    samples = [400.0, 450.0, 500.0, 510.0, 520.0, 550.0, 600.0, 660.0]
    for raw in samples:
        out = apply_residual(raw)
        print(f"  raw={raw:.0f}  →  {out:.2f}  (delta {out - raw:+.2f})")
    # Smooth: monotone non-decreasing through the correction span
    prev = apply_residual(500.0)
    for raw in (520.0, 550.0, 600.0, 660.0):
        cur = apply_residual(raw)
        assert_true(cur + 1e-6 >= prev, f"non-monotone at {raw}: {prev}→{cur}")
        prev = cur
    # Midpoint 520–660: raw 590 → true 550
    mid = apply_residual(590.0)
    assert_true(abs(mid - 550.0) < 0.5, f"mid 590→550: {mid}")


def test_geometry_legacy_field_audit_still_holds() -> None:
    """Pre-residual geometry preds at old inverted y (audit continuity)."""
    expected = {
        200.0: (177.30, 25.0),
        400.0: (400.63, 3.0),
        500.0: (502.39, 3.0),
    }
    for actual, display in FIELD_LEGACY:
        y_down = y_down_from_legacy_display(display)
        spot_y = y_down + (float(H) - 1.0) * 0.5
        pred = laser_distance_mm_corrected_geometry(spot_y)
        exp, tol = expected[actual]
        assert_true(abs(pred - exp) < 0.5, f"geo drift: {pred} vs {exp}")
        assert_true(abs(pred - actual) <= tol, f"geo residual {actual}: {pred - actual}")


def test_corrected_not_a_global_scale_of_original() -> None:
    ys = [spot_y_for_original_mm(250.0), spot_y_for_original_mm(600.0)]
    ratios = []
    for y in ys:
        o = laser_distance_mm_original(y)
        c = laser_distance_mm_corrected_geometry(y)
        ratios.append(c / o)
    assert_true(
        abs(ratios[0] - ratios[1]) > 0.02,
        f"geometry should not be pure scale; ratios={ratios}",
    )


def main() -> int:
    tests = [
        test_original_equation_preserved,
        test_legacy_scale_still_maps_448_to_300,
        test_geometry_intact_before_residual,
        test_residual_identity_below_500,
        test_residual_long_range_observations,
        test_long_range_physical_observations,
        test_near_range_unchanged_by_residual,
        test_intermediate_400_to_600,
        test_geometry_legacy_field_audit_still_holds,
        test_corrected_not_a_global_scale_of_original,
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
        print(f"{fails} laser height cal tests failed")
        return 1
    print(f"All {len(tests)} laser height cal tests passed")
    print(
        "Residual table: identity raw<=500; 520→500; 660→600. "
        "Beyond raw 660 uses end-segment slope (unvalidated)."
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
