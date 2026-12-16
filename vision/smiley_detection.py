import math
from config import (
    EYE_MAX_AREA_RATIO,
    EYE_MAX_SIZE_DIFF_RATIO,
    EYE_MAX_SPACING_RATIO,
    EYE_MIN_AREA_RATIO,
    EYE_MIN_PIXELS,
    EYE_MIN_SPACING_RATIO,
    FACE_DARK_GRAY_MAX,
    FACE_MAX_ASPECT,
    FACE_MIN_DIAMETER_PX,
    FACE_MOUTH_CURVATURE_RATIO,
    FACE_PARTIAL_MIN_DARK_SECTORS,
    FACE_RIM_SAMPLE_FRACTIONS,
    FACE_RING_FILL_MAX,
    FACE_RING_FILL_MIN,
    FACE_RING_MIN_DARK_SECTORS,
    FEATURE_INNER_RADIUS_RATIO,
    FEATURE_MAX_SPAN_RATIO,
    LABELS,
    HARMED,
    MAX_FEATURE_BLOBS,
    MAX_PARTIAL_ARCS,
    MOUTH_BAND_FRACTION,
    MOUTH_MAX_OFFSET_RATIO,
    MOUTH_MIN_DEPTH_RATIO,
    MOUTH_MIN_EYE_SPAN_RATIO,
    MOUTH_MIN_SPAN_RATIO,
    MOUTH_SAMPLE_RADIUS_RATIO,
    PARTIAL_MAX_FILL,
    PARTIAL_MIN_ASPECT,
    STABLE,
    UNHARMED,
)


# Orient the face axes using the eye line and the mouth position.
def face_frame(eye1, eye2, mouth_center):
    ux = eye2[0] - eye1[0]
    uy = eye2[1] - eye1[1]
    eye_distance_px = math.sqrt(ux * ux + uy * uy)
    if eye_distance_px == 0:
        return None
    ux, uy = ux / eye_distance_px, uy / eye_distance_px
    mx = (eye1[0] + eye2[0]) / 2.0
    my = (eye1[1] + eye2[1]) / 2.0
    vx, vy = -uy, ux
    if (mouth_center[0] - mx) * vx + (mouth_center[1] - my) * vy < 0:
        vx, vy = -vx, -vy
    return (mx, my), (ux, uy), (vx, vy)


# Measure mouth curvature in the face coordinate system.
def mouth_analysis(eye1, eye2, mouth_pts, band_fraction=MOUTH_BAND_FRACTION):
    n = len(mouth_pts)
    if n < 5:
        return None
    bx = sum(p[0] for p in mouth_pts) / n
    by = sum(p[1] for p in mouth_pts) / n
    frame = face_frame(eye1, eye2, (bx, by))
    if frame is None:
        return None
    (mx, my), eye_axis, mouth_axis = frame

    pts = []
    for x, y in mouth_pts:
        dx, dy = x - mx, y - my
        pts.append(
            (dx * eye_axis[0] + dy * eye_axis[1], dx * mouth_axis[0] + dy * mouth_axis[1], x, y)
        )

    u_min = min(p[0] for p in pts)
    u_max = max(p[0] for p in pts)
    width = u_max - u_min
    if width <= 0:
        return None

    band_px = band_fraction * width
    center_u = (u_min + u_max) / 2.0

    def band_mean(lo, hi):
        sel = [p for p in pts if lo <= p[0] <= hi]
        if not sel:
            return None
        count = len(sel)
        return (
            sum(p[1] for p in sel) / count,
            (sum(p[2] for p in sel) / count, sum(p[3] for p in sel) / count),
        )

    left = band_mean(u_min, u_min + band_px)
    right = band_mean(u_max - band_px, u_max)
    center = band_mean(center_u - band_px / 2.0, center_u + band_px / 2.0)
    if left is None or right is None or center is None:
        return None
    curvature = (center[0] - (left[0] + right[0]) / 2.0) / width
    return {
        "curvature": curvature,
        "left": left[1],
        "right": right[1],
        "center": center[1],
        "origin": (mx, my),
        "eye_axis": eye_axis,
        "mouth_axis": mouth_axis,
    }


def mouth_curvature(eye1, eye2, mouth_pts, band_fraction=MOUTH_BAND_FRACTION):
    a = mouth_analysis(eye1, eye2, mouth_pts, band_fraction)
    return None if a is None else a["curvature"]


def classify(eye1, eye2, mouth_pts, threshold=FACE_MOUTH_CURVATURE_RATIO):
    curvature = mouth_curvature(eye1, eye2, mouth_pts)
    if curvature is None:
        return None, None
    if curvature > threshold:
        return UNHARMED, curvature
    if curvature < -threshold:
        return HARMED, curvature
    return STABLE, curvature


def ring_geometry(blob, width, height):
    x, y, w, h = blob.rect
    if min(w, h) < FACE_MIN_DIAMETER_PX or max(w, h) > FACE_MAX_ASPECT * min(w, h):
        return None
    if x == 0 or y == 0 or x + w >= width or y + h >= height:
        return None
    if not FACE_RING_FILL_MIN <= blob.pixels / (w * h) <= FACE_RING_FILL_MAX:
        return None
    return (x + (w - 1) / 2, y + (h - 1) / 2, (w - 1) / 2, (h - 1) / 2)


def has_dark_outline(img, geometry, min_dark_sectors):
    cx, cy, radius_x_px, radius_y_px = geometry
    directions = (
        (1, 0),
        (0.707, 0.707),
        (0, 1),
        (-0.707, 0.707),
        (-1, 0),
        (-0.707, -0.707),
        (0, -1),
        (0.707, -0.707),
    )
    dark_sectors = 0
    for dx, dy in directions:
        for fraction in FACE_RIM_SAMPLE_FRACTIONS:
            x = int(cx + fraction * dx * radius_x_px + 0.5)
            y = int(cy + fraction * dy * radius_y_px + 0.5)
            if img.get_pixel((x, y)) <= FACE_DARK_GRAY_MAX:
                dark_sectors += 1
                break
    return dark_sectors >= min_dark_sectors


# Estimate a circle from a large connected arc without a full image search.
def partial_ring_geometries(blob, width, height):
    x, y, w, h = blob.rect
    diameter = max(w, h)
    # Accept partial rims when glare obscures part of the face outline.
    if diameter < FACE_MIN_DIAMETER_PX or min(w, h) < PARTIAL_MIN_ASPECT * diameter:
        return ()
    if blob.pixels < diameter or blob.pixels > PARTIAL_MAX_FILL * diameter * diameter:
        return ()
    radius = (diameter - 1) / 2
    if w >= h:
        centers = ((x + (w - 1) / 2, y + radius), (x + (w - 1) / 2, y + h - 1 - radius))
    else:
        centers = ((x + radius, y + (h - 1) / 2), (x + w - 1 - radius, y + (h - 1) / 2))
    result = []
    for cx, cy in centers:
        if (
            cx - radius > 0
            and cy - radius > 0
            and cx + radius < width - 1
            and cy + radius < height - 1
        ):
            result.append((cx, cy, radius, radius))
    return result


def pick_face_features(blobs, geometry):
    cx, cy, radius_x_px, radius_y_px = geometry
    radius = min(radius_x_px, radius_y_px)
    # Glare can wash out part of an eye; geometry and eye-size ratio must still agree.
    min_area = max(EYE_MIN_PIXELS, int(EYE_MIN_AREA_RATIO * math.pi * radius * radius))
    inner = []
    for blob in blobs:
        if not min_area <= blob.pixels <= EYE_MAX_AREA_RATIO * radius * radius:
            continue
        if max(blob.w, blob.h) > FEATURE_MAX_SPAN_RATIO * radius:
            continue
        if ((blob.cxf - cx) / radius_x_px) ** 2 + (
            (blob.cyf - cy) / radius_y_px
        ) ** 2 <= FEATURE_INNER_RADIUS_RATIO**2:
            inner.append(blob)
    inner.sort(key=lambda blob: blob.pixels, reverse=True)
    inner = inner[:MAX_FEATURE_BLOBS]

    best = None
    best_score = float("inf")
    for mouth in inner:
        mouth_span = max(mouth.w, mouth.h)
        if mouth_span < MOUTH_MIN_SPAN_RATIO * radius:
            continue
        for index, left in enumerate(inner):
            for right in inner[index + 1 :]:
                if left is mouth or right is mouth:
                    continue
                if mouth_span < MOUTH_MIN_EYE_SPAN_RATIO * max(left.w, left.h, right.w, right.h):
                    continue
                ratio = max(left.pixels, right.pixels) / min(left.pixels, right.pixels)
                # A glare spot can shrink one eye to a fraction of the other.
                if ratio > EYE_MAX_SIZE_DIFF_RATIO:
                    continue
                eye1, eye2 = (left.cxf, left.cyf), (right.cxf, right.cyf)
                distance = math.sqrt((eye1[0] - eye2[0]) ** 2 + (eye1[1] - eye2[1]) ** 2)
                if not EYE_MIN_SPACING_RATIO * radius <= distance <= EYE_MAX_SPACING_RATIO * radius:
                    continue
                origin, eye_axis, mouth_axis = face_frame(eye1, eye2, (mouth.cxf, mouth.cyf))
                dx, dy = mouth.cxf - origin[0], mouth.cyf - origin[1]
                if abs(dx * eye_axis[0] + dy * eye_axis[1]) > MOUTH_MAX_OFFSET_RATIO * radius:
                    continue
                depth = dx * mouth_axis[0] + dy * mouth_axis[1]
                center_depth = (cx - origin[0]) * mouth_axis[0] + (cy - origin[1]) * mouth_axis[1]
                if not 0 < center_depth < depth or depth < MOUTH_MIN_DEPTH_RATIO * radius:
                    continue
                score = ratio - mouth_span / radius
                if score < best_score:
                    best_score = score
                    best = eye1, eye2, mouth
    return best


def read_face(img, blobs, box, geometry):
    features = pick_face_features(blobs, geometry)
    if features is None:
        return None
    eye1, eye2, mouth = features
    cx, cy, radius_x_px, radius_y_px = geometry
    x, y, w, h = mouth.rect
    points = []
    for row in range(y, y + h):
        for column in range(x, x + w):
            distance = ((column - cx) / radius_x_px) ** 2 + ((row - cy) / radius_y_px) ** 2
            if (
                distance <= MOUTH_SAMPLE_RADIUS_RATIO**2
                and img.get_pixel((column, row)) <= FACE_DARK_GRAY_MAX
            ):
                points.append((column, row))
    label, curvature = classify(eye1, eye2, points)
    if label is None:
        return None
    return box, eye1, eye2, mouth.rect, LABELS[label], curvature


# Yield (box, eye1, eye2, mouth_box, label, curvature) for each face.
def detect_faces(img):
    blobs = img.find_blobs(
        [(0, FACE_DARK_GRAY_MAX)], x_stride=1, y_stride=1, area_threshold=4, pixels_threshold=4
    )
    found = False
    for ring in blobs:
        geometry = ring_geometry(ring, img.width(), img.height())
        if geometry is not None and has_dark_outline(img, geometry, FACE_RING_MIN_DARK_SECTORS):
            face = read_face(img, blobs, ring.rect, geometry)
            if face is not None:
                found = True
                yield face
    if found:
        return

    # Estimate the face outline from partial arcs when glare hides part of its edge.
    arcs = sorted(blobs, key=lambda blob: blob.pixels, reverse=True)[:MAX_PARTIAL_ARCS]
    for arc in arcs:
        for geometry in partial_ring_geometries(arc, img.width(), img.height()):
            if has_dark_outline(img, geometry, FACE_PARTIAL_MIN_DARK_SECTORS):
                cx, cy, radius_x_px, radius_y_px = geometry
                box = (
                    int(cx - radius_x_px),
                    int(cy - radius_y_px),
                    int(2 * radius_x_px + 1),
                    int(2 * radius_y_px + 1),
                )
                face = read_face(img, blobs, box, geometry)
                if face is not None:
                    yield face
                    return  # One rebuilt face per frame; overlapping arcs would duplicate it.


def draw_faces(img, faces):
    color = (0, 255, 255)
    for box, eye1, eye2, mouth_box, label, _ in faces:
        img.draw_rectangle(box, color=color, thickness=2)
        img.draw_rectangle(mouth_box, color=color)
        for x, y in (eye1, eye2):
            img.draw_cross((int(x), int(y)), color=color, size=4)
        img.draw_string((box[0], max(0, box[1] - 10)), label, color=color)
