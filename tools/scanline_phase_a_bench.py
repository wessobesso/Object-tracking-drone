#!/usr/bin/env python3
"""
Offline prototype: 8-connected scanline Phase A vs A–D + Approach 1 pixel BFS.

Host-only. Does not modify production firmware or flash the ESP32.
Timings are host (PC) measurements and must not be treated as ESP32 predictions.

Visited/green use a host-side 1-byte-per-pixel plane for speed; results are
packed to the same bitset layout as production for equality checks. Algorithm
control flow matches the intended firmware Phase A variants.
"""
from __future__ import annotations

import math
import sys
import time
import tracemalloc
from dataclasses import dataclass, field
from pathlib import Path
from typing import Callable, List, Optional, Tuple

sys.path.insert(0, str(Path(__file__).resolve().parent))
from detect_equiv_test import (  # noqa: E402
    BITS,
    COLOR_GREEN,
    Config,
    Detection,
    H,
    N,
    Point,
    Rect,
    W,
    bit_get,
    bit_set,
    build_color_lut,
    fill_enclosed,
    rgb565_value,
    same_det,
    split_index,
)

GREEN565 = 0x07E0
WHITE565 = 0xFFFF
BLACK565 = 0x0000
RED565 = 0xF800


@dataclass
class PhaseStats:
    queue_ops: int = 0  # pushes + pops
    pixels_marked: int = 0
    span_fills: int = 0
    seeds_pushed: int = 0


def pack_plane(plane: bytearray) -> bytearray:
    """Pack 0/1 plane into production-style bitset."""
    out = bytearray(BITS)
    for i, v in enumerate(plane):
        if v:
            out[i >> 3] |= 1 << (i & 7)
    return out


def green_plane_from_frame(frame: List[int], lut: bytearray) -> bytearray:
    g = bytearray(N)
    for i, p in enumerate(frame):
        if lut[p] & COLOR_GREEN:
            g[i] = 1
    return g


def class_green_bitset(green: bytearray) -> bytearray:
    return pack_plane(green)


# ---------------------------------------------------------------------------
# Reference: pixel BFS Phase A (matches production semantics)
# ---------------------------------------------------------------------------
def phase_a_bfs(
    green: bytearray,
    visited: bytearray,
    queue: List[int],
) -> PhaseStats:
    visited[:] = b"\x00" * N
    st = PhaseStats()
    head = tail = 0
    # Local binds for hot path.
    vis = visited
    gr = green

    def mark_outside(x: int, y: int) -> None:
        nonlocal tail
        i = y * W + x
        if vis[i] or gr[i]:
            return
        vis[i] = 1
        st.pixels_marked += 1
        queue[tail] = i
        tail += 1
        st.queue_ops += 1
        st.seeds_pushed += 1

    for x in range(W):
        mark_outside(x, 0)
        if H > 1:
            mark_outside(x, H - 1)
    for y in range(1, H - 1):
        mark_outside(0, y)
        if W > 1:
            mark_outside(W - 1, y)

    while head < tail:
        idx = queue[head]
        head += 1
        st.queue_ops += 1
        y = idx // W
        x = idx - y * W
        for dy in (-1, 0, 1):
            ny = y + dy
            if ny < 0 or ny >= H:
                continue
            for dx in (-1, 0, 1):
                if dx == 0 and dy == 0:
                    continue
                nx = x + dx
                if 0 <= nx < W:
                    mark_outside(nx, ny)
    return st


# ---------------------------------------------------------------------------
# Prototype: 8-connected scanline Phase A
# ---------------------------------------------------------------------------
def phase_a_scanline(
    green: bytearray,
    visited: bytearray,
    stack: List[int],
) -> PhaseStats:
    """
    Mark-on-discover 8-connected scanline (matches production).
    Each push marks a full span ⇒ peak ≤ N; no silent drops.
    """
    visited[:] = b"\x00" * N
    st = PhaseStats()
    top = 0

    def fillable(i: int) -> bool:
        return (not visited[i]) and (not green[i])

    def mark_and_push_span(y: int, x_hint: int) -> bool:
        nonlocal top
        row = y * W
        if not fillable(row + x_hint):
            return False
        x1 = x_hint
        while x1 > 0 and fillable(row + x1 - 1):
            x1 -= 1
        x2 = x_hint
        while x2 < W - 1 and fillable(row + x2 + 1):
            x2 += 1
        for xi in range(x1, x2 + 1):
            visited[row + xi] = 1
            st.pixels_marked += 1
        if top >= N:
            raise RuntimeError("scanline stack overflow")
        stack[top] = row + x1
        top += 1
        st.queue_ops += 1
        st.seeds_pushed += 1
        st.span_fills += 1
        return True

    def seed_row_spans(y: int) -> None:
        x = 0
        row = y * W
        while x < W:
            if fillable(row + x):
                mark_and_push_span(y, x)
                while x < W and visited[row + x] and not green[row + x]:
                    x += 1
            else:
                x += 1

    def seed_col_spans(x: int) -> None:
        y = 1
        while y < H - 1:
            if fillable(y * W + x):
                mark_and_push_span(y, x)
                while y < H - 1:
                    j = y * W + x
                    if (not visited[j]) or green[j]:
                        break
                    y += 1
            else:
                y += 1

    seed_row_spans(0)
    if H > 1:
        seed_row_spans(H - 1)
    if H > 2:
        seed_col_spans(0)
        if W > 1:
            seed_col_spans(W - 1)

    while top > 0:
        top -= 1
        idx = stack[top]
        st.queue_ops += 1
        if (not visited[idx]) or green[idx]:
            continue
        y = idx // W
        x = idx - y * W
        x1 = x
        while x1 > 0 and visited[y * W + x1 - 1] and not green[y * W + x1 - 1]:
            x1 -= 1
        x2 = x
        while x2 < W - 1 and visited[y * W + x2 + 1] and not green[y * W + x2 + 1]:
            x2 += 1
        for ny in (y - 1, y + 1):
            if ny < 0 or ny >= H:
                continue
            nrow = ny * W
            sx = x1 - 1 if x1 > 0 else 0
            ex = x2 + 1 if x2 < W - 1 else W - 1
            while sx <= ex:
                if fillable(nrow + sx):
                    mark_and_push_span(ny, sx)
                    while sx <= ex and not fillable(nrow + sx):
                        sx += 1
                else:
                    sx += 1
    return st


# ---------------------------------------------------------------------------
# Growth with injectable Phase A (detection / mask compare)
# ---------------------------------------------------------------------------
def best_green_with_phase_a(
    pixels: List[int],
    cfg: Config,
    green: bytearray,
    visited: bytearray,
    work: List[int],
    phase_a: Callable[[bytearray, bytearray, List[int]], PhaseStats],
) -> Tuple[Detection, bytearray, PhaseStats]:
    st = phase_a(green, visited, work)
    outside = pack_plane(visited)

    best = Detection()
    best_score = -1.0
    for seed in range(N):
        if visited[seed] or not green[seed]:
            continue
        head = 0
        tail = 0
        work[tail] = seed
        tail += 1
        visited[seed] = 1
        minx, miny, maxx, maxy = W, H, -1, -1
        sum_v = 0
        while head < tail:
            idx = work[head]
            head += 1
            y = idx // W
            x = idx - y * W
            sum_v += rgb565_value(pixels[idx])
            if x < minx:
                minx = x
            if x > maxx:
                maxx = x
            if y < miny:
                miny = y
            if y > maxy:
                maxy = y
            for dy in (-1, 0, 1):
                ny = y + dy
                if ny < 0 or ny >= H:
                    continue
                for dx in (-1, 0, 1):
                    if dx == 0 and dy == 0:
                        continue
                    nx = x + dx
                    if nx < 0 or nx >= W:
                        continue
                    ni = ny * W + nx
                    if visited[ni]:
                        continue
                    take = green[ni] or (rgb565_value(pixels[ni]) >= 150)
                    if not take:
                        continue
                    visited[ni] = 1
                    work[tail] = ni
                    tail += 1
        area = tail
        bw = maxx - minx + 1
        bh = maxy - miny + 1
        if not area or bw <= 0 or bh <= 0:
            continue
        if area < cfg.min_green_area or bw < cfg.min_green_side or bh < cfg.min_green_side:
            continue
        mean_v = sum_v / float(area)
        score = float(area)
        cand = Detection(
            found=True,
            box=Rect(minx, miny, bw, bh),
            center=Point(minx + (bw - 1) // 2, miny + (bh - 1) // 2),
            area=area,
            mean_value=int(mean_v + 0.5),
        )
        if score > best_score:
            best_score = score
            best = cand
    return best, outside, st


# ---------------------------------------------------------------------------
# Frame builders
# ---------------------------------------------------------------------------
def blank(fill: int = BLACK565) -> List[int]:
    return [fill] * N


def put_rect(frame: List[int], x0: int, y0: int, x1: int, y1: int, p: int) -> None:
    for y in range(max(0, y0), min(H, y1)):
        base = y * W
        for x in range(max(0, x0), min(W, x1)):
            frame[base + x] = p


def put_px(frame: List[int], x: int, y: int, p: int) -> None:
    if 0 <= x < W and 0 <= y < H:
        frame[y * W + x] = p


def rnd565(s: int) -> Tuple[int, int]:
    s = (s * 1664525 + 1013904223) & 0xFFFFFFFF
    return (s >> 16) & 0xFFFF, s


@dataclass
class Case:
    name: str
    frame: List[int]


def adversarial_cases() -> List[Case]:
    cases: List[Case] = []

    cases.append(Case("no_green", blank(BLACK565)))

    f = blank(BLACK565)
    for x in range(W):
        put_px(f, x, 0, GREEN565)
        put_px(f, x, H - 1, GREEN565)
    for y in range(H):
        put_px(f, 0, y, GREEN565)
        put_px(f, W - 1, y, GREEN565)
    cases.append(Case("entire_border_green", f))

    f = blank(BLACK565)
    put_rect(f, 0, 0, 40, 1, GREEN565)
    put_rect(f, 60, 40, 140, 100, GREEN565)
    cases.append(Case("green_touching_border", f))

    f = blank(BLACK565)
    put_rect(f, 40, 30, 160, 120, GREEN565)
    put_rect(f, 70, 30, 130, 90, BLACK565)
    cases.append(Case("green_u_shape", f))

    f = blank(BLACK565)
    put_rect(f, 50, 30, 150, 110, GREEN565)
    put_rect(f, 70, 50, 130, 90, BLACK565)
    put_rect(f, 90, 60, 110, 75, WHITE565)
    cases.append(Case("green_o_enclosed_highlight", f))

    f2 = blank(GREEN565)
    for x in range(W):
        put_px(f2, x, 0, BLACK565)
    for y in range(1, 60):
        if y % 2 == 1:
            put_px(f2, 5, y, BLACK565)
            put_px(f2, 6, y, GREEN565)
        else:
            put_px(f2, 5, y, GREEN565)
            put_px(f2, 6, y, BLACK565)
    cases.append(Case("diagonal_only_corridor", f2))

    f = blank(GREEN565)
    for y in range(H):
        put_px(f, 100, y, BLACK565)
    for x in range(W):
        put_px(f, x, 0, BLACK565)
    cases.append(Case("thin_1px_corridor", f))

    f = blank(BLACK565)
    put_rect(f, 40, 30, 160, 120, GREEN565)
    put_px(f, 100, 70, BLACK565)
    put_px(f, 101, 80, WHITE565)
    cases.append(Case("single_pixel_holes", f))

    f = blank(BLACK565)
    put_rect(f, 60, 40, 140, 100, GREEN565)
    put_rect(f, 90, 60, 110, 80, WHITE565)
    cases.append(Case("enclosed_highlight_core", f))

    f = blank(BLACK565)
    s = 0xA5A5
    for i in range(N):
        v, s = rnd565(s)
        if (v & 7) == 0:
            f[i] = GREEN565
    cases.append(Case("speckled_green", f))

    cases.append(Case("all_green", blank(GREEN565)))

    f = blank(BLACK565)
    put_rect(f, 60, 40, 140, 100, GREEN565)
    put_rect(f, 85, 55, 100, 70, WHITE565)
    put_px(f, 100, 110, WHITE565)
    put_px(f, 101, 110, RED565)
    put_px(f, 100, 111, RED565)
    cases.append(Case("typical_object", f))

    return cases


def random_cases(count: int, seed0: int = 0xC0FFEE) -> List[Case]:
    cases: List[Case] = []
    seed = seed0
    for fidx in range(count):
        frame = [0] * N
        for i in range(N):
            frame[i], seed = rnd565(seed)
        put_rect(frame, 60, 40, 140, 100, GREEN565)
        put_rect(frame, 85, 55, 100, 70, WHITE565)
        frame[110 * W + 100] = WHITE565
        frame[110 * W + 101] = RED565
        if (fidx % 10) == 1:
            for x in range(40):
                frame[x] = GREEN565
        if (fidx % 10) == 2:
            put_rect(frame, 20, 20, 50, 50, GREEN565)
            put_rect(frame, 120, 60, 150, 90, GREEN565)
        cases.append(Case(f"random_{fidx}", frame))
    return cases


# ---------------------------------------------------------------------------
# Equivalence
# ---------------------------------------------------------------------------
@dataclass
class EqResult:
    passed: bool
    failures: List[str] = field(default_factory=list)
    cases_run: int = 0
    outside_checks: int = 0
    detection_checks: int = 0


def run_equivalence(lut: bytearray, cfg: Config) -> EqResult:
    result = EqResult(passed=True)
    vis_b = bytearray(N)
    vis_s = bytearray(N)
    q_b = [0] * N
    q_s = [0] * N
    work_b = [0] * N
    work_s = [0] * N
    mask_b = bytearray(BITS)
    mask_s = bytearray(BITS)

    adv = adversarial_cases()
    rand = random_cases(80)

    def check_outside(case: Case, green: bytearray) -> Optional[str]:
        phase_a_bfs(green, vis_b, q_b)
        phase_a_scanline(green, vis_s, q_s)
        out_b = pack_plane(vis_b)
        out_s = pack_plane(vis_s)
        result.outside_checks += 1
        if out_b == out_s:
            return None
        mism = next(i for i in range(N) if bit_get(out_b, i) != bit_get(out_s, i))
        x, y = split_index(mism, W)
        return (
            f"{case.name}: outside mismatch at ({x},{y}) "
            f"bfs={bit_get(out_b, mism)} scan={bit_get(out_s, mism)}"
        )

    def check_det_mask(case: Case, green: bytearray) -> List[str]:
        fails: List[str] = []
        green_b, out_b, _ = best_green_with_phase_a(
            case.frame, cfg, green, vis_b, work_b, phase_a_bfs
        )
        green_s, out_s, _ = best_green_with_phase_a(
            case.frame, cfg, green, vis_s, work_s, phase_a_scanline
        )
        result.detection_checks += 1
        if not same_det(green_b, green_s):
            fails.append(f"{case.name}: green detection differs")
        for i in range(BITS):
            mask_b[i] = mask_s[i] = 0
        for i, p in enumerate(case.frame):
            if lut[p] & COLOR_GREEN:
                bit_set(mask_b, i)
                bit_set(mask_s, i)
        fill_tmp_v = bytearray(BITS)
        fill_tmp_q = [0] * N
        fill_enclosed(mask_b, case.frame, fill_tmp_v, fill_tmp_q, out_b, True)
        fill_enclosed(mask_s, case.frame, fill_tmp_v, fill_tmp_q, out_s, True)
        if mask_b != mask_s:
            fails.append(f"{case.name}: filled green mask differs")
        return fails

    for case in adv:
        result.cases_run += 1
        green = green_plane_from_frame(case.frame, lut)
        msg = check_outside(case, green)
        if msg:
            result.failures.append(msg)
            result.passed = False
            continue
        for fail in check_det_mask(case, green):
            result.failures.append(fail)
            result.passed = False

    for case in rand:
        result.cases_run += 1
        green = green_plane_from_frame(case.frame, lut)
        msg = check_outside(case, green)
        if msg:
            result.failures.append(msg)
            result.passed = False

    for case in rand[:20]:
        result.cases_run += 1
        green = green_plane_from_frame(case.frame, lut)
        for fail in check_det_mask(case, green):
            result.failures.append(fail)
            result.passed = False

    return result


# ---------------------------------------------------------------------------
# Host benchmark
# ---------------------------------------------------------------------------
@dataclass
class BenchAgg:
    name: str
    times_s: List[float] = field(default_factory=list)
    queue_ops: List[int] = field(default_factory=list)
    pixels_marked: List[int] = field(default_factory=list)
    seeds: List[int] = field(default_factory=list)
    span_fills: List[int] = field(default_factory=list)

    def add(self, t: float, st: PhaseStats) -> None:
        self.times_s.append(t)
        self.queue_ops.append(st.queue_ops)
        self.pixels_marked.append(st.pixels_marked)
        self.seeds.append(st.seeds_pushed)
        self.span_fills.append(st.span_fills)

    def report(self) -> str:
        ts = self.times_s

        def avg(xs: List[float]) -> float:
            return sum(xs) / len(xs) if xs else 0.0

        def avg_i(xs: List[int]) -> float:
            return sum(xs) / len(xs) if xs else 0.0

        return (
            f"{self.name}:\n"
            f"  time_ms  avg={avg(ts)*1e3:.3f}  min={min(ts)*1e3:.3f}  "
            f"max={max(ts)*1e3:.3f}  (n={len(ts)})\n"
            f"  queue_ops avg={avg_i(self.queue_ops):.0f}  "
            f"min={min(self.queue_ops)}  max={max(self.queue_ops)}\n"
            f"  pixels_marked avg={avg_i(self.pixels_marked):.0f}\n"
            f"  seeds_pushed avg={avg_i(self.seeds):.0f}\n"
            f"  span_fills avg={avg_i(self.span_fills):.1f}"
        )


def run_benchmark(
    lut: bytearray, rounds: int = 24, iters_per: int = 40
) -> Tuple[BenchAgg, BenchAgg, dict]:
    greens: List[bytearray] = []
    for case in adversarial_cases() + random_cases(rounds):
        greens.append(green_plane_from_frame(case.frame, lut))
        if len(greens) >= rounds:
            break

    vis = bytearray(N)
    q = [0] * N
    stack = [0] * N
    bfs = BenchAgg("host_bfs_phase_a")
    scan = BenchAgg("host_scanline_phase_a")

    for g in greens[:3]:
        phase_a_bfs(g, vis, q)
        phase_a_scanline(g, vis, stack)

    # Time without tracemalloc (it heavily distorts host timings).
    for g in greens:
        for _ in range(iters_per):
            t0 = time.perf_counter()
            st = phase_a_bfs(g, vis, q)
            bfs.add(time.perf_counter() - t0, st)

            t0 = time.perf_counter()
            st = phase_a_scanline(g, vis, stack)
            scan.add(time.perf_counter() - t0, st)

    tracemalloc.start()
    phase_a_bfs(greens[0], vis, q)
    phase_a_scanline(greens[0], vis, stack)
    _, peak = tracemalloc.get_traced_memory()
    tracemalloc.stop()

    mem = {
        "tracemalloc_peak_kib_one_pair": round(peak / 1024.0, 1),
        "host_visited_plane_bytes": N,
        "production_bitset_bytes": BITS,
        "queue_capacity_entries": N,
        "queue_capacity_bytes_uint16": N * 2,
        "extra_production_buffers_for_scanline": 0,
        "note": "Host uses 1B/px planes for speed; production would keep bitsets. "
        "Scanline reuses the existing queue buffer — no new firmware allocations.",
    }
    return bfs, scan, mem


def main() -> int:
    cfg = Config()
    scale = float(N) / (320.0 * 240.0)
    cfg.min_green_area = max(1, int(cfg.min_green_area * scale + 0.5))
    cfg.min_green_side = max(1, int(cfg.min_green_side * math.sqrt(scale) + 0.5))
    cfg.max_laser_area = int(cfg.max_laser_area * scale + 0.5)

    print("=== Scanline Phase A offline prototype ===", flush=True)
    print(f"Geometry: {W}x{H} ({N} px); production bitset {BITS} B", flush=True)
    print("Building color LUT...", flush=True)
    lut = build_color_lut(cfg)

    print("\n--- Equivalence ---", flush=True)
    print("Adversarial: outside + green detection + filled mask", flush=True)
    print("Random x80: outside; random x20: detection + filled mask", flush=True)
    eq = run_equivalence(lut, cfg)
    if eq.passed:
        print(
            f"PASS: {eq.cases_run} case runs; "
            f"{eq.outside_checks} outside checks; "
            f"{eq.detection_checks} detection/mask checks",
            flush=True,
        )
    else:
        print(f"FAIL: {len(eq.failures)} failure(s)", flush=True)
        for msg in eq.failures[:20]:
            print(" ", msg, flush=True)

    print("\n--- Host performance benchmark (NOT ESP32) ---", flush=True)
    print("WARNING: host timings do not predict ESP32 timings.", flush=True)
    bfs, scan, mem = run_benchmark(lut, rounds=24, iters_per=40)
    print(bfs.report(), flush=True)
    print(scan.report(), flush=True)
    bfs_avg = sum(bfs.times_s) / len(bfs.times_s)
    scan_avg = sum(scan.times_s) / len(scan.times_s)
    speedup = bfs_avg / scan_avg if scan_avg > 0 else float("inf")
    q_bfs = sum(bfs.queue_ops) / len(bfs.queue_ops)
    q_scan = sum(scan.queue_ops) / len(scan.queue_ops)
    print(f"Host speedup (bfs/scan): {speedup:.2f}x", flush=True)
    print(
        f"Host queue_ops: {q_bfs:.0f} -> {q_scan:.0f} "
        f"({(1.0 - q_scan / q_bfs) * 100.0:.1f}% fewer)",
        flush=True,
    )
    print("Memory:", flush=True)
    for k, v in mem.items():
        print(f"  {k}: {v}", flush=True)

    print("\n--- Summary flags ---", flush=True)
    print(f"exact_outside_match: {eq.passed}", flush=True)
    print(f"adversarial_and_random_pass: {eq.passed}", flush=True)
    print(f"host_avg_speedup: {speedup:.2f}x", flush=True)
    return 0 if eq.passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
