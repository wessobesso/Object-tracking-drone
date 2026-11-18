#!/usr/bin/env python3
"""Regression: AE must not dim/raise-block on ordinary tracked laser bloom alone.

Mirrors the decision logic in main.cpp::auto_exposure_nudge (keep in sync).
"""
from __future__ import annotations

EXPOSURE_MIN = 50
EXPOSURE_MAX = 430
EXPOSURE_STEP_NEAR = 10
EXPOSURE_STEP_FAR = 25
EXPOSURE_STEP = EXPOSURE_STEP_NEAR
AE_BRIGHT_V_HIGH = 125
AE_DARK_V_LOW = 40
AE_DARK_P20_LOW = 35
AE_BRIGHT_HEADROOM = 85
AE_BRIGHT_V_FAR = 145
AE_DARK_V_FAR = 28
AE_DARK_P20_FAR = 25
AE_HOT_PERMILLE_HIGH = 15
AE_SAT_PERMILLE_DIM = 10
AE_SAT_PERMILLE_BLOCK_RAISE = 4
AE_SOFT_EXP_CEILING_WHEN_HOT = 360


def decide(
    exposure: int,
    *,
    bright_v: int = 50,
    dark_v: int = 30,
    dark_p20: int = 25,
    hot_permille: int = 0,
    sat_permille: int = 0,
    bloom: int = 0,
) -> int:
    sat_hot = sat_permille >= AE_SAT_PERMILLE_DIM
    sat_block = sat_permille >= AE_SAT_PERMILLE_BLOCK_RAISE
    laser_white_flood = hot_permille >= AE_HOT_PERMILLE_HIGH
    quadrant_bright = bright_v >= AE_BRIGHT_V_HIGH
    highlights_hot = sat_hot or laser_white_flood or quadrant_bright

    next_e = exposure
    too_bright = highlights_hot
    dark_needs = dark_v <= AE_DARK_V_LOW or dark_p20 <= AE_DARK_P20_LOW
    too_dark = (
        dark_needs
        and bright_v < AE_BRIGHT_HEADROOM
        and not too_bright
        and not sat_block
    )
    step = EXPOSURE_STEP_NEAR
    if too_bright:
        far = (
            bright_v >= AE_BRIGHT_V_FAR
            or sat_permille >= AE_SAT_PERMILLE_DIM * 2
            or hot_permille >= AE_HOT_PERMILLE_HIGH * 2
        )
        if far:
            step = EXPOSURE_STEP_FAR
        next_e = exposure - step
    elif too_dark:
        far = dark_v <= AE_DARK_V_FAR or dark_p20 <= AE_DARK_P20_FAR
        if far:
            step = EXPOSURE_STEP_FAR
        next_e = exposure + step

    if next_e < EXPOSURE_MIN:
        next_e = EXPOSURE_MIN
    if next_e > EXPOSURE_MAX:
        next_e = EXPOSURE_MAX

    if highlights_hot and AE_SOFT_EXP_CEILING_WHEN_HOT < EXPOSURE_MAX:
        soft = AE_SOFT_EXP_CEILING_WHEN_HOT
        if next_e > soft and next_e > exposure:
            next_e = exposure
        if exposure > soft:
            down_step = (
                EXPOSURE_STEP_FAR
                if (
                    bright_v >= AE_BRIGHT_V_FAR
                    or sat_permille >= AE_SAT_PERMILLE_DIM * 2
                )
                else EXPOSURE_STEP_NEAR
            )
            down = exposure - down_step
            if down < soft:
                down = soft
            if down < EXPOSURE_MIN:
                down = EXPOSURE_MIN
            if next_e >= exposure:
                next_e = down
    return next_e


def assert_true(cond: bool, msg: str) -> None:
    if not cond:
        raise AssertionError(msg)


def test_tracked_laser_dark_scene_no_bloom_dim() -> None:
    # Dark scene (enter-dark, not FAR), normal salvaged laser bloom, low sat/hot.
    exp = 290
    for bloom in (50, 58, 48, 100):
        nxt = decide(
            exp,
            bright_v=50,
            dark_v=35,
            dark_p20=30,
            hot_permille=2,
            sat_permille=1,
            bloom=bloom,
        )
        assert_true(
            nxt >= exp,
            f"bloom={bloom} must not dim: {exp} -> {nxt}",
        )
        assert_true(
            nxt == exp + EXPOSURE_STEP_NEAR,
            f"dark scene should raise near-step: bloom={bloom} {exp} -> {nxt}",
        )


def test_tracked_laser_does_not_walk_down() -> None:
    exp = 400
    for _ in range(20):
        nxt = decide(
            exp,
            bright_v=60,
            dark_v=45,
            dark_p20=40,
            hot_permille=1,
            sat_permille=0,
            bloom=58,
        )
        assert_true(nxt == exp, f"hold expected with bloom-only, got {exp}->{nxt}")
        exp = nxt


def test_saturated_scene_still_dims() -> None:
    nxt = decide(
        300,
        bright_v=80,
        dark_v=50,
        dark_p20=45,
        hot_permille=0,
        sat_permille=12,
        bloom=0,
    )
    assert_true(nxt == 290, f"sat should dim: got {nxt}")


def test_hot_permille_dims() -> None:
    nxt = decide(
        300,
        bright_v=80,
        dark_v=50,
        dark_p20=45,
        hot_permille=20,
        sat_permille=0,
        bloom=0,
    )
    assert_true(nxt == 290, f"hot_permille should dim: got {nxt}")


def test_soft_ceiling_on_sat() -> None:
    nxt = decide(
        400,
        bright_v=80,
        dark_v=50,
        dark_p20=45,
        hot_permille=0,
        sat_permille=12,
        bloom=58,  # bloom present must not be required
    )
    assert_true(nxt == 390, f"step toward soft ceil: got {nxt}")
    # Keep stepping while sat hot and above soft ceil
    e = 370
    e = decide(e, sat_permille=12, bright_v=80, dark_v=50, dark_p20=45, bloom=58)
    assert_true(e == 360, f"should land on soft ceil: got {e}")


def test_soft_ceiling_not_on_bloom_alone() -> None:
    nxt = decide(
        400,
        bright_v=60,
        dark_v=50,
        dark_p20=45,
        hot_permille=0,
        sat_permille=0,
        bloom=58,
    )
    assert_true(nxt == 400, f"bloom alone must not soft-ceil: got {nxt}")


def test_no_laser_unchanged_dark_raise() -> None:
    nxt = decide(
        290,
        bright_v=50,
        dark_v=35,
        dark_p20=30,
        hot_permille=0,
        sat_permille=0,
        bloom=0,
    )
    assert_true(nxt == 300, f"no-laser dark raise: got {nxt}")


def test_far_dark_uses_large_step() -> None:
    nxt = decide(
        200,
        bright_v=50,
        dark_v=20,
        dark_p20=15,
        hot_permille=0,
        sat_permille=0,
        bloom=0,
    )
    assert_true(nxt == 225, f"far dark should +25: got {nxt}")


def test_far_dark_engages_sooner() -> None:
    # dark_v=28 is enter-dark (40) but now also FAR (threshold 28).
    nxt = decide(
        200,
        bright_v=50,
        dark_v=28,
        dark_p20=30,
        hot_permille=0,
        sat_permille=0,
        bloom=0,
    )
    assert_true(nxt == 225, f"border far dark should +25: got {nxt}")


def test_far_bright_uses_large_step() -> None:
    nxt = decide(
        300,
        bright_v=170,
        dark_v=80,
        dark_p20=70,
        hot_permille=0,
        sat_permille=0,
        bloom=0,
    )
    assert_true(nxt == 275, f"far bright should -25: got {nxt}")


def test_far_bright_engages_sooner() -> None:
    # bright_v=145 is past enter (125) and now FAR (threshold 145).
    nxt = decide(
        300,
        bright_v=145,
        dark_v=80,
        dark_p20=70,
        hot_permille=0,
        sat_permille=0,
        bloom=0,
    )
    assert_true(nxt == 275, f"border far bright should -25: got {nxt}")


def test_near_step_between_enter_and_far() -> None:
    # Mid-band overshoot: enter dim but not FAR → ±10.
    nxt = decide(
        300,
        bright_v=130,
        dark_v=80,
        dark_p20=70,
        hot_permille=0,
        sat_permille=0,
        bloom=0,
    )
    assert_true(nxt == 290, f"near bright should -10: got {nxt}")


def test_hold_in_hysteresis_band() -> None:
    nxt = decide(
        290,
        bright_v=100,
        dark_v=50,
        dark_p20=45,
        hot_permille=0,
        sat_permille=0,
        bloom=0,
    )
    assert_true(nxt == 290, f"mid band must hold: got {nxt}")


def main() -> int:
    tests = [
        test_tracked_laser_dark_scene_no_bloom_dim,
        test_tracked_laser_does_not_walk_down,
        test_saturated_scene_still_dims,
        test_hot_permille_dims,
        test_soft_ceiling_on_sat,
        test_soft_ceiling_not_on_bloom_alone,
        test_no_laser_unchanged_dark_raise,
        test_far_dark_uses_large_step,
        test_far_dark_engages_sooner,
        test_far_bright_uses_large_step,
        test_far_bright_engages_sooner,
        test_near_step_between_enter_and_far,
        test_hold_in_hysteresis_band,
    ]
    failed = 0
    for t in tests:
        try:
            t()
            print(f"PASS {t.__name__}")
        except AssertionError as e:
            failed += 1
            print(f"FAIL {t.__name__}: {e}")
    if failed:
        print(f"{failed} ae bloom policy tests failed")
        return 1
    print(f"All {len(tests)} ae bloom policy tests passed")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
