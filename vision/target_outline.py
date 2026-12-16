# Target outline: find the circle, check its edge, refit it, validate it.
import math
from config import BLOB_FILL_MAX, BLOB_FILL_MIN, BLOB_MIN_AREA_FACTOR, BLOB_MIN_PIXELS_FACTOR
from config import BLOB_STRIDE, EDGE_MARGIN_PERCENT, GLARE_MIN_ASPECT_PERCENT, GLARE_MIN_RGB_CHANNEL
from config import HOUGH_MARGIN_PX, HOUGH_MAX_CANDIDATES, HOUGH_RADIUS_MARGIN_PX, HOUGH_STRIDE
from config import HOUGH_VOTE_THRESHOLD, INNER_EDGE_BAND_INDEX, MAX_CANDIDATES, MAX_REFITS
from config import OFFSET_FIXED_POINT_BITS, OFFSET_HALF, OUTER_EDGE_BAND_INDEX
from config import OUTLINE_DOWNSCALE_FIRST, OUTLINE_MIN_RGB_CONTRAST, OUTLINE_MIN_VOTES
from config import OUTLINE_THRESHOLDS, REFIT_MIN_POINTS, REFIT_MIN_VOTES, REFIT_RAY_START_PERCENT
from config import REFIT_RAY_STEP_PX, REFIT_RAY_STOP_PERCENT, REFIT_TOLERANCE_MIN_PX
from config import REFIT_TOLERANCE_RATIO, SAMPLE_OFFSETS, TARGET_MAX_RADIUS_PX
from config import TARGET_MIN_ASPECT_PERCENT, TARGET_MIN_RADIUS_PX, TARGET_SEARCH_MARGIN_PX
from config import TARGET_TRACK_MARGIN_PX, TRACK_MAX_RADIUS_CHANGE_PX, UNIT_VECTORS, WIDEN_PERCENT
from target_color import has_ring_transitions, is_wall, read_rings, valid_rings


def has_margin(img, outline):
    x, y, radius_x, radius_y = outline
    margin_x_px = (EDGE_MARGIN_PERCENT * radius_x + 99) // 100
    margin_y_px = (EDGE_MARGIN_PERCENT * radius_y + 99) // 100
    return (
        margin_x_px <= x < img.width() - margin_x_px
        and margin_y_px <= y < img.height() - margin_y_px
    )


def outline_votes(img, rgb_to_lab, outline, stop_at_minimum=False):
    if not has_margin(img, outline):
        return 0

    x, y, radius_x, radius_y = outline
    votes = 0
    get_pixel = img.get_pixel
    # Check contrast against the background to distinguish the outer edge from inner rings.
    for inner, outer in zip(
        SAMPLE_OFFSETS[INNER_EDGE_BAND_INDEX], SAMPLE_OFFSETS[OUTER_EDGE_BAND_INDEX]
    ):
        far_x = x + ((outer[0] * radius_x + OFFSET_HALF) >> OFFSET_FIXED_POINT_BITS)
        far_y = y + ((outer[1] * radius_y + OFFSET_HALF) >> OFFSET_FIXED_POINT_BITS)
        far = get_pixel((far_x, far_y))
        if not is_wall(rgb_to_lab(far)):
            continue
        near_x = x + ((inner[0] * radius_x + OFFSET_HALF) >> OFFSET_FIXED_POINT_BITS)
        near_y = y + ((inner[1] * radius_y + OFFSET_HALF) >> OFFSET_FIXED_POINT_BITS)
        near = get_pixel((near_x, near_y))
        if (
            abs(far[0] - near[0]) + abs(far[1] - near[1]) + abs(far[2] - near[2])
            >= OUTLINE_MIN_RGB_CONTRAST
        ):
            votes += 1
            if stop_at_minimum and votes == OUTLINE_MIN_VOTES:
                return votes
    return votes


def outlines_near(circle, previous):
    dx = circle[0] - previous[0]
    dy = circle[1] - previous[1]
    radius_change = max(abs(circle[2] - previous[2]), abs(circle[3] - previous[3]))
    return (
        dx * dx + dy * dy <= TARGET_TRACK_MARGIN_PX**2
        and radius_change <= TRACK_MAX_RADIUS_CHANGE_PX
    )


def validate_ring_geometry(img, rgb_to_lab, outline, ring_colors):
    if has_ring_transitions(img, rgb_to_lab, outline, ring_colors):
        return outline

    # Retry with a slightly wider outline; color and contrast checks stay strict.
    x, y, radius_x, radius_y = outline
    widened_outline = (
        x,
        y,
        radius_x + (WIDEN_PERCENT * radius_x + 50) // 100,
        radius_y + (WIDEN_PERCENT * radius_y + 50) // 100,
    )
    if (
        outline_votes(img, rgb_to_lab, widened_outline, stop_at_minimum=True) >= OUTLINE_MIN_VOTES
        and read_rings(img, rgb_to_lab, widened_outline) == ring_colors
        and has_ring_transitions(img, rgb_to_lab, widened_outline, ring_colors)
    ):
        return widened_outline
    return None


# Least-squares (Kasa) circle through points, in centered coordinates.
def fit_circle(points):
    n = len(points)
    mx = sum(p[0] for p in points) / n
    my = sum(p[1] for p in points) / n
    suu = svv = suv = su3 = sv3 = suvv = svuu = 0.0
    for px, py in points:
        centered_x, centered_y = px - mx, py - my
        uu, vv = centered_x * centered_x, centered_y * centered_y
        suu += uu
        svv += vv
        suv += centered_x * centered_y
        su3 += uu * centered_x
        sv3 += vv * centered_y
        suvv += centered_x * vv
        svuu += centered_y * uu
    det = suu * svv - suv * suv
    if det <= 1e-6:
        return None
    bu, bv = (su3 + suvv) / 2, (sv3 + svuu) / 2
    uc = (bu * svv - bv * suv) / det
    vc = (bv * suu - bu * suv) / det
    return mx + uc, my + vc, math.sqrt(uc * uc + vc * vc + (suu + svv) / n)


# Refit the circle from edge points on rays; glare-hit rays are skipped.
def refit_outline(img, rgb_to_lab, outline):
    x, y, radius_x, radius_y = outline
    radius_px = max(radius_x, radius_y)
    width, height = img.width(), img.height()
    get_pixel = img.get_pixel
    points = []
    for ux, uy in UNIT_VECTORS:
        ray_px = (REFIT_RAY_START_PERCENT * radius_px) // 100
        ray_stop_px = (REFIT_RAY_STOP_PERCENT * radius_px) // 100
        while ray_px <= ray_stop_px:
            px, py = int(x + ux * ray_px + 0.5), int(y + uy * ray_px + 0.5)
            if not (0 <= px < width and 0 <= py < height):
                break
            pixel = get_pixel((px, py))
            if min(pixel) >= GLARE_MIN_RGB_CHANNEL:
                break
            if is_wall(rgb_to_lab(pixel)):
                points.append((x + ux * (ray_px - 1), y + uy * (ray_px - 1)))
                break
            ray_px += REFIT_RAY_STEP_PX
    if len(points) < REFIT_MIN_POINTS:
        return None
    circle = fit_circle(points)
    if circle is None:
        return None
    center_x_px, center_y_px, fit_radius_px = circle
    tolerance_px = max(REFIT_TOLERANCE_MIN_PX, REFIT_TOLERANCE_RATIO * fit_radius_px)
    kept = [
        p
        for p in points
        if abs(math.sqrt((p[0] - center_x_px) ** 2 + (p[1] - center_y_px) ** 2) - fit_radius_px)
        <= tolerance_px
    ]
    if len(kept) < len(points):
        # Washed-out ring colors can look like wall; refit without them.
        circle = fit_circle(kept) if len(kept) >= REFIT_MIN_POINTS else None
        if circle is None:
            return None
        center_x_px, center_y_px, fit_radius_px = circle
    fit_radius_px = int(fit_radius_px + 0.5)
    if not TARGET_MIN_RADIUS_PX <= fit_radius_px <= TARGET_MAX_RADIUS_PX:
        return None
    return int(center_x_px + 0.5), int(center_y_px + 0.5), fit_radius_px, fit_radius_px


# Return (outline, edge_votes, ring_colors, refitted); refitted=True means a refit was tried.
def check_outline(img, rgb_to_lab, outline, can_refit):
    edge_votes = outline_votes(img, rgb_to_lab, outline)
    ring_colors = read_rings(img, rgb_to_lab, outline) if edge_votes >= OUTLINE_MIN_VOTES else None
    if ring_colors is not None or not can_refit or edge_votes < REFIT_MIN_VOTES:
        return outline, edge_votes, ring_colors, False
    refit = refit_outline(img, rgb_to_lab, outline)
    if refit is not None:
        refit_votes = outline_votes(img, rgb_to_lab, refit)
        if refit_votes >= OUTLINE_MIN_VOTES:
            refit_ring_colors = read_rings(img, rgb_to_lab, refit)
            if refit_ring_colors is not None or edge_votes < OUTLINE_MIN_VOTES:
                return refit, refit_votes, refit_ring_colors, True
    return outline, edge_votes, ring_colors, True


# Return (outline, ring_colors), or None; unreadable rings are None.
def find_target(img, rgb_to_lab, previous_circle):
    width, height = img.width(), img.height()
    search_roi_px = (0, TARGET_SEARCH_MARGIN_PX, width, height - 2 * TARGET_SEARCH_MARGIN_PX)
    min_radius_px, max_radius_px = TARGET_MIN_RADIUS_PX, TARGET_MAX_RADIUS_PX
    if previous_circle is not None:
        x, y, radius_x, radius_y = previous_circle
        radius_px = (radius_x + radius_y) // 2
        min_radius_px = max(TARGET_MIN_RADIUS_PX, radius_px - TARGET_TRACK_MARGIN_PX)
        max_radius_px = min(TARGET_MAX_RADIUS_PX, radius_px + TARGET_TRACK_MARGIN_PX)
        reach = max(radius_x, radius_y) + 2 * TARGET_TRACK_MARGIN_PX
        left, top = max(0, x - reach), max(0, y - reach)
        right, bottom = min(width, x + reach + 1), min(height, y + reach + 1)
        search_roi_px = (left, top, right - left, bottom - top)

    blobs = img.find_blobs(
        OUTLINE_THRESHOLDS,
        roi=search_roi_px,
        x_stride=BLOB_STRIDE,
        y_stride=BLOB_STRIDE,
        area_threshold=min_radius_px * min_radius_px * BLOB_MIN_AREA_FACTOR,
        pixels_threshold=min_radius_px * BLOB_MIN_PIXELS_FACTOR,
    )
    candidates = []
    roi_left, roi_top, roi_width, roi_height = search_roi_px
    for blob in blobs:
        left, top, w, h = blob.rect
        if (
            left <= roi_left
            or top <= roi_top
            or left + w >= roi_left + roi_width
            or top + h >= roi_top + roi_height
        ):
            continue
        radius_px = (w + h) // 4
        outline = (left + w // 2, top + h // 2, w // 2, h // 2)
        if min(w, h) * 100 < max(w, h) * TARGET_MIN_ASPECT_PERCENT:
            # Glare cut one side: keep the longer side and let refit_outline center it.
            if min(w, h) * 100 < max(w, h) * GLARE_MIN_ASPECT_PERCENT:
                continue
            radius_px = max(w, h) // 2
            outline = (left + w // 2, top + h // 2, radius_px, radius_px)
        if not min_radius_px <= radius_px <= max_radius_px:
            continue
        if not BLOB_FILL_MIN <= blob.pixels / (w * h) <= BLOB_FILL_MAX:
            continue
        candidates.append((blob.pixels, outline))

    candidates.sort(reverse=True)
    false_target = None
    provisional_outline = None
    best_edge_votes = OUTLINE_MIN_VOTES - 1
    refit_count = 0
    for _, outline in candidates[:MAX_CANDIDATES]:
        outline, edge_votes, ring_colors, refitted = check_outline(
            img, rgb_to_lab, outline, refit_count < MAX_REFITS
        )
        refit_count += refitted
        if edge_votes < OUTLINE_MIN_VOTES:
            continue
        if ring_colors is not None:
            result = outline, ring_colors
            if valid_rings(ring_colors):
                return result
            if false_target is None:
                false_target = result
        elif edge_votes > best_edge_votes:
            best_edge_votes = edge_votes
            provisional_outline = outline, None
    return false_target or provisional_outline


# Return (outline, ring_colors), or None; unreadable rings are None.
def find_outline(img, rgb_to_lab, scale_divisor):
    # Use grayscale for Hough geometry and retain RGB for ring colors.
    reduced = img.to_grayscale(x_scale=1 / scale_divisor, y_scale=1 / scale_divisor, copy=True)
    circles = reduced.find_circles(
        threshold=HOUGH_VOTE_THRESHOLD * OUTLINE_DOWNSCALE_FIRST // scale_divisor,
        x_stride=HOUGH_STRIDE,
        y_stride=HOUGH_STRIDE,
        r_step=1,
        x_margin=HOUGH_MARGIN_PX,
        y_margin=HOUGH_MARGIN_PX,
        r_margin=HOUGH_RADIUS_MARGIN_PX,
        r_min=(TARGET_MIN_RADIUS_PX + scale_divisor - 1) // scale_divisor,
        r_max=TARGET_MAX_RADIUS_PX // scale_divisor + 1,
    )
    circles.sort(key=lambda circle: circle.magnitude, reverse=True)
    false_target = None
    provisional_outline = None
    provisional_score = (0, 0)
    refit_count = 0
    for circle in circles[:HOUGH_MAX_CANDIDATES]:
        x, y, radius_px = (
            circle.x * scale_divisor,
            circle.y * scale_divisor,
            circle.r * scale_divisor,
        )
        if not TARGET_MIN_RADIUS_PX <= radius_px <= TARGET_MAX_RADIUS_PX:
            continue
        outline, edge_votes, ring_colors, refitted = check_outline(
            img, rgb_to_lab, (x, y, radius_px, radius_px), refit_count < MAX_REFITS
        )
        refit_count += refitted
        radius_px = outline[2]
        if edge_votes < OUTLINE_MIN_VOTES:
            continue
        if ring_colors is not None:
            result = outline, ring_colors
            if valid_rings(ring_colors):
                return result
            if false_target is None:
                false_target = result
        elif (edge_votes, radius_px) > provisional_score:
            provisional_outline = outline, None
            provisional_score = (edge_votes, radius_px)
    return false_target or provisional_outline
