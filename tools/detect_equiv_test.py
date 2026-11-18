#!/usr/bin/env python3
"""Host equivalence: A–D + Approach 1 + Approach 2 (scanline Phase A) vs BFS reference."""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Callable, List, Optional, Tuple

W, H = 200, 148
N = W * H
BITS = (N + 7) // 8
K_ENCLOSED_HIGHLIGHT_V = 150
COLOR_GREEN = 1
COLOR_LASER = 2
COLOR_LASER_CHROMA = 4
FRAMES = 80
GREEN565 = 0x07E0
WHITE565 = 0xFFFF
BLACK565 = 0x0000
RED565 = 0xF800


def bit_get(buf: bytearray, i: int) -> bool:
    return (buf[i >> 3] & (1 << (i & 7))) != 0


def bit_set(buf: bytearray, i: int) -> None:
    buf[i >> 3] |= 1 << (i & 7)


def rgb565_value(p: int) -> int:
    r = ((((p >> 11) & 31) * 255 + 15) // 31) & 0xFF
    g = ((((p >> 5) & 63) * 255 + 31) // 63) & 0xFF
    b = (((p & 31) * 255 + 15) // 31) & 0xFF
    return max(r, g, b)


def split_index(idx: int, width: int) -> Tuple[int, int]:
    y = idx // width
    return idx - y * width, y


@dataclass
class Config:
    min_green_area: int = 800
    min_green_side: int = 20
    green_h_min: int = 28
    green_h_max: int = 90
    green_s_min: int = 70
    green_v_min: int = 35
    laser_s_max: int = 80
    laser_v_min: int = 235
    max_laser_area: int = 150
    baseline_mm: float = 100.4
    laser_angle_deg: float = 5.14
    focal_length_mm: float = 1.40
    pixel_size_mm: float = 0.0034
    laser_centroid_softcap: int = 245
    laser_min_density_pct: int = 28
    laser_tiny_core_min_area: int = 3
    laser_tiny_core_min_peak: int = 245
    laser_tiny_core_min_mean: int = 230
    laser_tiny_core_min_density_pct: int = 40
    laser_merge_link_px: int = 8
    laser_max_box_side: int = 24
    laser_max_merged_area: int = 0
    laser_dual_peak_sep_px: int = 6
    laser_dual_peak_min_v: int = 230


@dataclass
class Point:
    x: int = 0
    y: int = 0


@dataclass
class Rect:
    x: int = 0
    y: int = 0
    width: int = 0
    height: int = 0


@dataclass
class Detection:
    found: bool = False
    box: Optional[Rect] = None
    center: Optional[Point] = None
    area: int = 0
    mean_value: int = 0
    mean_brightness: int = 0
    chroma_support: int = 0
    density_pct: int = 0
    reject_flags: int = 0

    def __post_init__(self):
        if self.box is None:
            self.box = Rect()
        if self.center is None:
            self.center = Point()


def rgb565_to_hsv(p: int) -> Tuple[int, int, int]:
    r = ((p >> 11) & 31) * (255.0 / 31.0)
    g = ((p >> 5) & 63) * (255.0 / 63.0)
    b = (p & 31) * (255.0 / 31.0)
    mx, mn = max(r, g, b), min(r, g, b)
    d = mx - mn
    h = 0.0
    if d > 0.0:
        if mx == r:
            h = 60.0 * (((g - b) / d) % 6.0)
        elif mx == g:
            h = 60.0 * (((b - r) / d) + 2.0)
        else:
            h = 60.0 * (((r - g) / d) + 4.0)
    if h < 0.0:
        h += 360.0
    return int(h * 0.5 + 0.5) & 0xFF, (
        0 if mx <= 0.0 else int(d * 255.0 / mx + 0.5) & 0xFF
    ), int(mx + 0.5) & 0xFF


def green_from_hsv(h: int, s: int, v: int, c: Config) -> bool:
    if h < c.green_h_min or h > c.green_h_max or v < c.green_v_min:
        return False
    if s >= c.green_s_min:
        return True
    return s >= 30 and v >= 170


def laser_red_core(h: int, s: int, v: int) -> bool:
    return (h <= 10 or h >= 150) and s >= 50 and v >= 190


def laser_pixel(p: int, c: Config) -> bool:
    h, s, v = rgb565_to_hsv(p)
    if v >= c.laser_v_min and s <= c.laser_s_max:
        return True
    return laser_red_core(h, s, v)


def laser_chromatic_support(p: int) -> bool:
    h, s, v = rgb565_to_hsv(p)
    return laser_red_core(h, s, v) or (
        (h <= 10 or h >= 150) and s >= 45 and v >= 170
    )


def build_color_lut(c: Config) -> bytearray:
    lut = bytearray(65536)
    for p in range(65536):
        h, s, v = rgb565_to_hsv(p)
        flags = 0
        if green_from_hsv(h, s, v, c):
            flags |= COLOR_GREEN
        if laser_pixel(p, c):
            flags |= COLOR_LASER
        if laser_chromatic_support(p):
            flags |= COLOR_LASER_CHROMA
        lut[p] = flags
    return lut


def same_det(a: Detection, b: Detection) -> bool:
    return (
        a.found == b.found
        and a.box.x == b.box.x
        and a.box.y == b.box.y
        and a.box.width == b.box.width
        and a.box.height == b.box.height
        and a.center.x == b.center.x
        and a.center.y == b.center.y
        and a.area == b.area
        and a.mean_value == b.mean_value
    )


def phase_a_bfs(visited: bytearray, queue: List[int], is_green_fn: Callable[[int], bool]) -> None:
    """Reference outside flood (pre–Approach 2 pixel BFS)."""
    for i in range(BITS):
        visited[i] = 0
    head = tail = 0

    def mark_outside(x: int, y: int) -> None:
        nonlocal tail
        i = y * W + x
        if bit_get(visited, i) or is_green_fn(i):
            return
        bit_set(visited, i)
        if tail < N:
            queue[tail] = i
            tail += 1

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
        x, y = split_index(idx, W)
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


def phase_a_scanline(
    visited: bytearray,
    queue: List[int],
    is_green_fn: Callable[[int], bool],
    peak_out: Optional[List[int]] = None,
) -> None:
    """
    Production Approach 2: mark-on-discover scanline outside flood.
    Each push marks a full span (≥1 new pixel) ⇒ peak stack ≤ N with no drops.
    """
    for i in range(BITS):
        visited[i] = 0
    top = 0
    peak = 0

    def fillable(i: int) -> bool:
        return (not bit_get(visited, i)) and (not is_green_fn(i))

    def span_bounds(y: int, x_seed: int) -> Tuple[int, int]:
        x1 = x_seed
        while x1 > 0:
            i = y * W + (x1 - 1)
            if (not bit_get(visited, i)) or is_green_fn(i):
                break
            x1 -= 1
        x2 = x_seed
        while x2 < W - 1:
            i = y * W + (x2 + 1)
            if (not bit_get(visited, i)) or is_green_fn(i):
                break
            x2 += 1
        return x1, x2

    def mark_and_push_span(y: int, x_hint: int) -> bool:
        nonlocal top, peak
        hint = y * W + x_hint
        if not fillable(hint):
            return False
        x1 = x_hint
        while x1 > 0 and fillable(y * W + (x1 - 1)):
            x1 -= 1
        x2 = x_hint
        while x2 < W - 1 and fillable(y * W + (x2 + 1)):
            x2 += 1
        for xi in range(x1, x2 + 1):
            bit_set(visited, y * W + xi)
        if top >= N:
            raise RuntimeError("scanline stack overflow — capacity proof violated")
        queue[top] = y * W + x1
        top += 1
        if top > peak:
            peak = top
        return True

    def seed_row_spans(y: int) -> None:
        x = 0
        while x < W:
            if fillable(y * W + x):
                mark_and_push_span(y, x)
                while x < W and bit_get(visited, y * W + x) and not is_green_fn(y * W + x):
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
                    if (not bit_get(visited, j)) or is_green_fn(j):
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
        idx = queue[top]
        if (not bit_get(visited, idx)) or is_green_fn(idx):
            continue
        x, y = split_index(idx, W)
        x1, x2 = span_bounds(y, x)
        for ny in (y - 1, y + 1):
            if ny < 0 or ny >= H:
                continue
            sx = x1 - 1 if x1 > 0 else 0
            ex = x2 + 1 if x2 < W - 1 else W - 1
            while sx <= ex:
                if fillable(ny * W + sx):
                    mark_and_push_span(ny, sx)
                    while sx <= ex and not fillable(ny * W + sx):
                        sx += 1
                else:
                    sx += 1

    if peak_out is not None:
        peak_out.append(peak)


def best_component(
    pixels: List[int],
    cfg: Config,
    visited: bytearray,
    queue: List[int],
    is_green_fn: Callable[[int], bool],
    laser_mode: bool,
    support_lut: Optional[bytearray],
    outside_out: Optional[bytearray] = None,
    phase_a: str = "scanline",
) -> Tuple[Detection, Optional[bytearray]]:
    best = Detection()
    for i in range(BITS):
        visited[i] = 0
    outside_snap = None
    if not laser_mode:
        if phase_a == "bfs":
            phase_a_bfs(visited, queue, is_green_fn)
        else:
            phase_a_scanline(visited, queue, is_green_fn)
        if outside_out is not None:
            outside_out[:] = visited
            outside_snap = bytearray(outside_out)

    best_score = -1.0
    for seed in range(N):
        if bit_get(visited, seed) or not is_green_fn(seed):
            continue
        head = 0
        tail = 0
        queue[tail] = seed
        tail += 1
        bit_set(visited, seed)
        minx, miny, maxx, maxy = W, H, -1, -1
        sum_v = 0
        sum_w = sum_wx = sum_wy = 0
        laser_support = 0
        peak_v = 0
        peak_x = peak_y = 0
        while head < tail:
            idx = queue[head]
            head += 1
            x, y = split_index(idx, W)
            vv = rgb565_value(pixels[idx])
            sum_v += vv
            if laser_mode:
                w = vv
                if cfg.laser_centroid_softcap and w > cfg.laser_centroid_softcap:
                    w = cfg.laser_centroid_softcap
                sum_w += w
                sum_wx += w * x
                sum_wy += w * y
                if vv >= peak_v:
                    peak_v, peak_x, peak_y = vv, x, y
                if support_lut and (support_lut[pixels[idx]] & COLOR_LASER_CHROMA):
                    laser_support += 1
            minx, maxx = min(minx, x), max(maxx, x)
            miny, maxy = min(miny, y), max(maxy, y)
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
                    if bit_get(visited, ni):
                        continue
                    take = is_green_fn(ni) or (
                        not laser_mode and rgb565_value(pixels[ni]) >= K_ENCLOSED_HIGHLIGHT_V
                    )
                    if not take:
                        continue
                    bit_set(visited, ni)
                    if tail < N:
                        queue[tail] = ni
                        tail += 1
        area = tail
        bw, bh = maxx - minx + 1, maxy - miny + 1
        if not area or bw <= 0 or bh <= 0:
            continue
        if not laser_mode:
            if area < cfg.min_green_area or bw < cfg.min_green_side or bh < cfg.min_green_side:
                continue
        else:
            aspect = float(max(bw, bh)) / float(min(bw, bh))
            mean_u = sum_v // area
            box_area = bw * bh
            density_pct = (area * 100) // box_area if box_area else 0
            if area < 2 or area > cfg.max_laser_area or aspect > 3.5:
                continue
            if density_pct < cfg.laser_min_density_pct:
                continue
            if mean_u < (185 if area <= 8 else 200):
                continue
            if peak_v < 210:
                continue
            if support_lut is not None:
                tiny_hot = (
                    area >= cfg.laser_tiny_core_min_area
                    and area <= 8
                    and mean_u >= cfg.laser_tiny_core_min_mean
                    and peak_v >= cfg.laser_tiny_core_min_peak
                    and density_pct >= cfg.laser_tiny_core_min_density_pct
                )
                if not tiny_hot:
                    min_chroma = 1 if area <= 6 else 2
                    if laser_support < min_chroma or laser_support * 100 < area * 2:
                        continue
        mean_v = float(sum_v) / float(area)
        if laser_mode and sum_w > 0:
            cx = (sum_wx + sum_w // 2) // sum_w
            cy = (sum_wy + sum_w // 2) // sum_w
        elif laser_mode:
            cx, cy = peak_x, peak_y
        else:
            cx = minx + (bw - 1) // 2
            cy = miny + (bh - 1) // 2
        out_minx, out_miny, out_bw, out_bh, out_area = minx, miny, bw, bh, area
        dens = 0
        chroma = laser_support if laser_mode else 0
        if laser_mode:
            box_area = bw * bh
            dens = (area * 100) // box_area if box_area else 0
        candidate = Detection(
            True,
            Rect(out_minx, out_miny, out_bw, out_bh),
            Point(cx, cy),
            out_area,
            peak_v if laser_mode else int(mean_v + 0.5),
            int(mean_v + 0.5),
            chroma,
            dens,
            0,
        )
        if laser_mode:
            dens_f = dens / 100.0
            chroma_frac = chroma / float(out_area) if out_area else 0.0
            long_s = max(out_bw, out_bh)
            short_s = min(out_bw, out_bh)
            aspect_ex = (long_s / short_s - 1.0) if short_s else 0.0
            score = (
                float(peak_v)
                * math.sqrt(float(out_area))
                * (0.40 + 0.60 * dens_f)
                * (1.0 + 2.0 * chroma_frac)
                / (1.0 + 0.35 * aspect_ex)
            )
        else:
            score = float(area)
        if score > best_score:
            best_score = score
            best = candidate
    return best, outside_snap


def fill_enclosed(
    green_bits: bytearray,
    pixels: List[int],
    visited: bytearray,
    queue: List[int],
    outside: Optional[bytearray],
    outside_valid: bool,
) -> None:
    if outside_valid and outside is not None:
        outside_bits = outside
    else:
        for i in range(BITS):
            visited[i] = 0
        head = tail = 0

        def mark_outside(x: int, y: int) -> None:
            nonlocal tail
            i = y * W + x
            if bit_get(visited, i) or bit_get(green_bits, i):
                return
            bit_set(visited, i)
            if tail < N:
                queue[tail] = i
                tail += 1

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
            x, y = split_index(idx, W)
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
        outside_bits = visited
    for i in range(N):
        if bit_get(green_bits, i) or bit_get(outside_bits, i):
            continue
        if rgb565_value(pixels[i]) >= K_ENCLOSED_HIGHLIGHT_V:
            bit_set(green_bits, i)


def _height_residual(raw_mm: float) -> float:
    # Mirror kLaserHeightResidualCorrected (identity below 500 mm).
    table = [(500.0, 500.0), (520.0, 500.0), (660.0, 600.0)]
    if not (raw_mm > 0 and math.isfinite(raw_mm)):
        return float("nan")
    if raw_mm <= table[0][0]:
        return raw_mm
    if raw_mm >= table[-1][0]:
        (r0, t0), (r1, t1) = table[-2], table[-1]
        return t0 + (raw_mm - r0) / (r1 - r0) * (t1 - t0)
    for i in range(len(table) - 1):
        (r0, t0), (r1, t1) = table[i], table[i + 1]
        if r0 <= raw_mm <= r1:
            return t0 + (raw_mm - r0) / (r1 - r0) * (t1 - t0)
    return raw_mm


def laser_distance_mm(y: float, height: int, cfg: Config) -> float:
    # Mirror LASER_HEIGHT_CORRECTED: geometry then residual.
    if height <= 0 or cfg.focal_length_mm <= 0.0:
        return float("nan")
    b_mm = 90.0
    phi_deg = 10.763
    y_down = y - (float(height) - 1.0) * 0.5
    tan_theta = y_down * 3.0 * cfg.pixel_size_mm / cfg.focal_length_mm
    denom = math.tan(phi_deg * math.pi / 180.0) + tan_theta
    if denom <= 1e-6:
        return float("nan")
    mm = b_mm / denom
    if not math.isfinite(mm) or mm <= 0.0 or mm >= 10000.0:
        return float("nan")
    return _height_residual(mm)


def rnd565(s: int) -> Tuple[int, int]:
    s = (s * 1664525 + 1013904223) & 0xFFFFFFFF
    return (s >> 16) & 0xFFFF, s


def put_rect(frame: List[int], x0: int, y0: int, x1: int, y1: int, p: int) -> None:
    for y in range(max(0, y0), min(H, y1)):
        for x in range(max(0, x0), min(W, x1)):
            frame[y * W + x] = p


def put_px(frame: List[int], x: int, y: int, p: int) -> None:
    if 0 <= x < W and 0 <= y < H:
        frame[y * W + x] = p


def make_random_frame(seed: int, f: int) -> Tuple[List[int], int]:
    frame = [0] * N
    for i in range(N):
        frame[i], seed = rnd565(seed)
    put_rect(frame, 60, 40, 140, 100, GREEN565)
    put_rect(frame, 85, 55, 100, 70, WHITE565)
    frame[110 * W + 100] = WHITE565
    frame[110 * W + 101] = RED565
    frame[111 * W + 100] = RED565
    if (f % 10) == 1:
        for x in range(40):
            frame[x] = GREEN565
    if (f % 10) == 2:
        put_rect(frame, 20, 20, 50, 50, GREEN565)
        put_rect(frame, 120, 60, 150, 90, GREEN565)
    return frame, seed


def adversarial_frames() -> List[Tuple[str, List[int]]]:
    out: List[Tuple[str, List[int]]] = []

    out.append(("no_green", [BLACK565] * N))

    f = [BLACK565] * N
    for x in range(W):
        put_px(f, x, 0, GREEN565)
        put_px(f, x, H - 1, GREEN565)
    for y in range(H):
        put_px(f, 0, y, GREEN565)
        put_px(f, W - 1, y, GREEN565)
    out.append(("entire_border_green", f))

    f = [BLACK565] * N
    put_rect(f, 0, 0, 40, 1, GREEN565)
    put_rect(f, 60, 40, 140, 100, GREEN565)
    out.append(("green_touching_border", f))

    f = [BLACK565] * N
    put_rect(f, 40, 30, 160, 120, GREEN565)
    put_rect(f, 70, 30, 130, 90, BLACK565)
    out.append(("green_u_shape", f))

    f = [BLACK565] * N
    put_rect(f, 50, 30, 150, 110, GREEN565)
    put_rect(f, 70, 50, 130, 90, BLACK565)
    put_rect(f, 90, 60, 110, 75, WHITE565)
    out.append(("green_o_enclosed_highlight", f))

    f = [GREEN565] * N
    for x in range(W):
        put_px(f, x, 0, BLACK565)
    for y in range(1, 60):
        if y % 2 == 1:
            put_px(f, 5, y, BLACK565)
            put_px(f, 6, y, GREEN565)
        else:
            put_px(f, 5, y, GREEN565)
            put_px(f, 6, y, BLACK565)
    out.append(("diagonal_only_corridor", f))

    f = [GREEN565] * N
    for y in range(H):
        put_px(f, 100, y, BLACK565)
    for x in range(W):
        put_px(f, x, 0, BLACK565)
    out.append(("thin_1px_corridor", f))

    f = [BLACK565] * N
    put_rect(f, 40, 30, 160, 120, GREEN565)
    put_px(f, 100, 70, BLACK565)
    put_px(f, 101, 80, WHITE565)
    out.append(("single_pixel_holes", f))

    f = [BLACK565] * N
    put_rect(f, 60, 40, 140, 100, GREEN565)
    put_rect(f, 90, 60, 110, 80, WHITE565)
    out.append(("enclosed_highlight_core", f))

    f = [BLACK565] * N
    s = 0xA5A5
    for i in range(N):
        v, s = rnd565(s)
        if (v & 7) == 0:
            f[i] = GREEN565
    out.append(("speckled_green", f))

    out.append(("all_green", [GREEN565] * N))

    f = [BLACK565] * N
    put_rect(f, 60, 40, 140, 100, GREEN565)
    put_rect(f, 85, 55, 100, 70, WHITE565)
    put_px(f, 100, 110, WHITE565)
    put_px(f, 101, 110, RED565)
    put_px(f, 100, 111, RED565)
    out.append(("typical_object", f))

    # --- Max pending-span stress patterns ---
    chk = [BLACK565] * N
    for y in range(H):
        for x in range(W):
            if ((x + y) & 1) == 0:
                chk[y * W + x] = GREEN565
    out.append(("checkerboard", chk))

    vstripes = [BLACK565] * N
    for y in range(H):
        for x in range(W):
            if (x & 1) == 0:
                vstripes[y * W + x] = GREEN565
    out.append(("vstripes", vstripes))

    hstripes = [BLACK565] * N
    for y in range(H):
        for x in range(W):
            if (y & 1) == 0:
                hstripes[y * W + x] = GREEN565
    out.append(("hstripes", hstripes))

    # Dense single-pixel outside corridors from every border.
    maze = [GREEN565] * N
    for x in range(0, W, 2):
        for y in range(H):
            maze[y * W + x] = BLACK565
    for y in range(0, H, 2):
        for x in range(W):
            maze[y * W + x] = BLACK565
    out.append(("grid_corridors", maze))

    return out


def main() -> int:
    cfg = Config()
    scale = float(N) / (320.0 * 240.0)
    cfg.min_green_area = max(1, int(cfg.min_green_area * scale + 0.5))
    cfg.min_green_side = max(1, int(cfg.min_green_side * math.sqrt(scale) + 0.5))
    cfg.max_laser_area = int(cfg.max_laser_area * scale + 0.5)
    if cfg.laser_max_merged_area == 0:
        cfg.laser_max_merged_area = cfg.max_laser_area * 2

    print("Building color LUT...")
    lut = build_color_lut(cfg)

    vis_opt = bytearray(BITS)
    vis_ref = bytearray(BITS)
    outside_opt = bytearray(BITS)
    outside_ref = bytearray(BITS)
    class_green = bytearray(BITS)
    q_opt = [0] * N
    q_ref = [0] * N
    mask_opt = bytearray(BITS)
    mask_ref = bytearray(BITS)
    mask_laser_opt = bytearray(BITS)
    mask_laser_ref = bytearray(BITS)

    cases: List[Tuple[str, List[int]]] = list(adversarial_frames())
    seed = 0xC0FFEE
    for f in range(FRAMES):
        frame, seed = make_random_frame(seed, f)
        cases.append((f"random_{f}", frame))

    fails = 0
    peaks: List[int] = []
    for name, frame in cases:
        for i in range(BITS):
            class_green[i] = 0
        for i in range(N):
            if lut[frame[i]] & COLOR_GREEN:
                bit_set(class_green, i)

        green_pred_idx = lambda i: bit_get(class_green, i)  # Approach 1
        green_pred_lut = lambda i: (lut[frame[i]] & COLOR_GREEN) != 0
        laser_pred = lambda i: (lut[frame[i]] & COLOR_LASER) != 0

        for i in range(N):
            if bit_get(class_green, i) != ((lut[frame[i]] & COLOR_GREEN) != 0):
                print(f"FAIL {name}: class_green != COLOR_GREEN at {i}")
                return 1

        # Direct Phase A peak/overflow check (mark-on-discover must never drop).
        phase_a_scanline(vis_opt, q_opt, green_pred_idx, peaks)

        # Production: Approach 1 + Approach 2 scanline Phase A
        green_opt, out_opt = best_component(
            frame, cfg, vis_opt, q_opt, green_pred_idx, False, None, outside_opt,
            phase_a="scanline",
        )
        laser_opt, _ = best_component(
            frame, cfg, vis_opt, q_opt, laser_pred, True, lut, None
        )
        # Reference: LUT green + classic pixel-BFS Phase A
        green_ref, out_ref = best_component(
            frame, cfg, vis_ref, q_ref, green_pred_lut, False, None, outside_ref,
            phase_a="bfs",
        )
        laser_ref, _ = best_component(
            frame, cfg, vis_ref, q_ref, laser_pred, True, lut, None
        )

        for i in range(BITS):
            mask_opt[i] = mask_ref[i] = mask_laser_opt[i] = mask_laser_ref[i] = 0
        for i in range(N):
            flags = lut[frame[i]]
            if flags & COLOR_GREEN:
                bit_set(mask_opt, i)
                bit_set(mask_ref, i)
            if flags & COLOR_LASER:
                bit_set(mask_laser_opt, i)
                bit_set(mask_laser_ref, i)

        assert out_opt is not None and out_ref is not None
        fill_enclosed(mask_opt, frame, vis_opt, q_opt, out_opt, True)
        fill_enclosed(mask_ref, frame, vis_ref, q_ref, out_ref, True)

        height_opt = height_ref = float("nan")
        if laser_opt.found:
            mm = laser_distance_mm(float(laser_opt.center.y), H, cfg)
            if math.isfinite(mm):
                height_opt = mm / 10.0
        if laser_ref.found:
            mm = laser_distance_mm(float(laser_ref.center.y), H, cfg)
            if math.isfinite(mm):
                height_ref = mm / 10.0

        def fail(why: str) -> None:
            nonlocal fails
            print(f"FAIL {name}: {why}")
            fails += 1

        if out_opt != out_ref:
            fail("outside-region bitset")
        if not same_det(green_opt, green_ref):
            fail("green detection")
        if not same_det(laser_opt, laser_ref):
            fail("laser detection")
        if laser_opt.found or laser_ref.found:
            if laser_opt.center.x != laser_ref.center.x or laser_opt.center.y != laser_ref.center.y:
                fail("laser center")
            if math.isnan(height_opt) != math.isnan(height_ref) or (
                not math.isnan(height_opt) and abs(height_opt - height_ref) > 1e-3
            ):
                fail("height_cm")
        if mask_opt != mask_ref:
            fail("mask_green")
        if mask_laser_opt != mask_laser_ref:
            fail("mask_laser")

    if fails:
        print(f"Equivalence FAILED: {fails} checks")
        return 1
    max_peak = max(peaks) if peaks else 0
    print(
        f"Equivalence OK: {len(cases)} frames "
        f"({len(adversarial_frames())} adversarial + {FRAMES} random); "
        "scanline Phase A == BFS outside; Approach-1 + masks/boxes/centers/height identical"
    )
    print(
        f"Scanline stack: max_peak={max_peak} capacity={N} "
        f"(mark-on-discover; zero overflows)"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
