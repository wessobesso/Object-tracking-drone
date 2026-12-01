#!/usr/bin/env python3
"""Host mirror of physical laser triangulation models in green_detection_custom.h."""
from __future__ import annotations

import math

# Sensor & sampling constants (GC0308 640x480, CIF 400x296 @ 2/3 subsample, SAMPLE_STEP=2)
P = 0.0034
K = 3.0
H = 148  # sample height (CIF 296 / 2)

# Legacy Original model (preserved in green_detection_custom.h)
F_ORIG = 1.40
B_ORIG = 100.4
PHI_ORIG = 5.14

# Active physical triangulation geometry (no empirical table or polynomial)
# KLT-VM01-GC0308 datasheet EFL = 1.75 mm (DFOV = 2*atan(400*0.0034/1.75) = 75.7 deg)
F_CORR = 1.75
B_CORR = 90.0
PHI_CORR = 4.231

# Legacy single-point scale (archived path)
CAL_LEGACY = [(448.0, 300.0)]
LEGACY_SCALE = CAL_LEGACY[0][1] / CAL_LEGACY[0][0]


def assert_true(cond: bool, msg: str) -> None:
    if not cond:
        raise AssertionError(msg)


def laser_distance_mm_original(spot_y: float, height: int = H) -> float:
    y_down = spot_y - (float(height) - 1.0) * 0.5
    tan_theta = y_down * K * P / F_ORIG
    denom = math.tan(PHI_ORIG * math.pi / 180.0) + tan_theta
    if denom <= 1e-6:
        return float("nan")
    mm = B_ORIG / denom
    if not math.isfinite(mm) or mm <= 0.0 or mm >= 10000.0:
        return float("nan")
    return mm


def laser_distance_mm_corrected_geometry(spot_y: float, height: int = H) -> float:
    # CIF rows 0..295 center at 147.5; sample row sy is CIF row 2*sy -> cy = H/2 - 0.25 = 73.75
    y_down = spot_y - (float(height) * 0.5 - 0.25)
    tan_theta = y_down * K * P / F_CORR
    denom = math.tan(PHI_CORR * math.pi / 180.0) + tan_theta
    if denom <= 1e-6:
        return float("nan")
    mm = B_CORR / denom
    if not math.isfinite(mm) or mm <= 0.0 or mm >= 10000.0:
        return float("nan")
    return mm


def laser_distance_mm_corrected(spot_y: float, height: int = H) -> float:
    return laser_distance_mm_corrected_geometry(spot_y, height)


def calibrate_legacy(measured_mm: float) -> float:
    m, t = CAL_LEGACY[0]
    return measured_mm * (t / m)


def laser_distance_mm_legacy_scale(spot_y: float, height: int = H) -> float:
    return calibrate_legacy(laser_distance_mm_original(spot_y, height))


def spot_y_for_original_mm(target_mm: float) -> float:
    y0 = (float(H) - 1.0) * 0.5
    tan_need = B_ORIG / target_mm - math.tan(PHI_ORIG * math.pi / 180.0)
    return y0 + tan_need * F_ORIG / (K * P)


def spot_y_from_old_10_763_raw(raw_mm: float) -> float:
    """Recover sample row spot_y from old (B=90, phi=10.763, f=1.40, cy=73.5) reading."""
    tan_need = 90.0 / raw_mm - math.tan(10.763 * math.pi / 180.0)
    return 73.5 + tan_need * 1.40 / (K * P)


def test_datasheet_dfov_matches_efl() -> None:
    half_diag = math.hypot(640.0 / 2.0, 480.0 / 2.0) * P
    dfov = 2.0 * math.degrees(math.atan(half_diag / F_CORR))
    assert_true(abs(dfov - 75.6) < 0.2, f"DFOV mismatch: {dfov:.2f} deg")


def test_original_equation_preserved() -> None:
    y = spot_y_for_original_mm(300.0)
    z = laser_distance_mm_original(y)
    assert_true(abs(z - 300.0) < 0.5, f"original at 300 geometry: {z}")


def test_legacy_scale_still_maps_448_to_300() -> None:
    y = spot_y_for_original_mm(448.0)
    z = laser_distance_mm_legacy_scale(y)
    assert_true(abs(z - 300.0) < 0.5, f"legacy scale 448->300: {z}")


def test_center_ray_equals_b_over_tan_phi() -> None:
    cy = float(H) * 0.5 - 0.25
    z_center = B_CORR / math.tan(PHI_CORR * math.pi / 180.0)
    z = laser_distance_mm_corrected(cy)
    assert_true(abs(z - z_center) < 0.05, f"center Z {z} vs {z_center}")


def test_physical_fit_latest_bench_residuals() -> None:
    # Latest bench dataset (actual mm, recovered old-geometry raw mm)
    cases = [
        (190.0, 129.81),
        (200.0, 137.72),
        (300.0, 187.42),
        (400.0, 235.86),
    ]
    print("Physical triangulation (B=90.0, f=1.75, phi=4.231 deg, cy=73.75):")
    for actual, old_raw in cases:
        sy = spot_y_from_old_10_763_raw(old_raw)
        pred = laser_distance_mm_corrected(sy)
        err = pred - actual
        print(f"  actual={actual:5.1f}  spot_y={sy:6.2f}  pred={pred:6.2f}  err={err:+5.2f} mm")
        assert_true(abs(err) <= 5.0, f"residual > 5 mm at {actual}: {err:+.2f}")


def test_strictly_monotone_decreasing_with_spot_y() -> None:
    prev = laser_distance_mm_corrected(74.0)
    for sy in range(76, 148, 2):
        cur = laser_distance_mm_corrected(float(sy))
        assert_true(math.isfinite(cur) and cur < prev, f"non-monotone at sy={sy}: {prev}->{cur}")
        prev = cur
    # Above asymptote (denom <= 0) returns NaN safely
    assert_true(math.isnan(laser_distance_mm_corrected(0.0)), "above asymptote should be NaN")


def main() -> int:
    tests = [
        test_datasheet_dfov_matches_efl,
        test_original_equation_preserved,
        test_legacy_scale_still_maps_448_to_300,
        test_center_ray_equals_b_over_tan_phi,
        test_physical_fit_latest_bench_residuals,
        test_strictly_monotone_decreasing_with_spot_y,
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
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
