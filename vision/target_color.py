# Target colors: classify LAB colors and read the five rings of a target.
import math
from config import BLACK, BLACK_MAX_LIGHTNESS, BLUE, BLUE_MAX_B, CYAN_BLUE_WEIGHT, CYAN_GREEN_WEIGHT
from config import CYAN_MAX_A, CYAN_MAX_B, CYAN_MIN_RED_GAP, DARK_RED_DOMINANCE_DIVISOR
from config import DARK_RED_MIN_DOMINANCE, DARK_RED_MIN_RED, DEFAULT_WALL_LAB
from config import GRAY_BLACK_LIGHTNESS_RATIO, GRAY_BLACK_MAX_CHROMA_SQ, GREEN, GREEN_MAX_A
from config import GREEN_MAX_B, GREEN_MIN_B, GREEN_SATURATED_MAX_A, HUE_BLUE_MAX_DEG
from config import HUE_BLUE_MIN_DEG, HUE_RED_MAX_DEG, HUE_RED_MIN_DEG, HUE_YELLOW_MAX_DEG
from config import HUE_YELLOW_MIN_DEG, RING_MIN_VOTES, OFFSET_FIXED_POINT_BITS, OFFSET_HALF
from config import OUTER_EDGE_BAND_INDEX, PALE_MAX_BLACK_CHROMA, PALE_MIN_CHROMA, PALE_YELLOW_MAX_A
from config import PALE_YELLOW_MIN_A, PALE_YELLOW_MIN_B, PALE_YELLOW_MIN_B_OVER_WALL
from config import PALE_YELLOW_MIN_LIGHTNESS, PALE_YELLOW_MIN_RG_OVER_B, PINK_RED_MIN_A
from config import PINK_RED_MIN_A_OVER_B, PINK_RED_MIN_B, RED, RED_MIN_A, RED_MIN_B, ANGLE_COUNT
from config import RING_MIN_LEAD, SAMPLE_OFFSETS, SHADOW_BLACK_LIGHTNESS_RATIO, SHADOW_HUE_MAX_DEG
from config import SHADOW_HUE_MIN_DEG, TARGET_COLOR_NAMES, TARGET_COLOR_VALUES, TARGET_MAX_TOTAL
from config import TARGET_MIN_TOTAL, TRANSITION_MIN_VOTES, TRANSITION_OFFSETS, UNKNOWN
from config import WALL_MAX_CHROMA, WALL_MIN_LIGHTNESS, YELLOW, YELLOW_MAX_A, YELLOW_MIN_A
from config import YELLOW_MIN_B, YELLOW_MIN_LIGHTNESS


# Classify a LAB color; wall_lab is the local wall (lightness, a, b) or None.
def color_index(lab, rgb, wall_lab=None):
    lightness, a, b = lab
    if lightness <= BLACK_MAX_LIGHTNESS:
        red, green, blue = rgb
        if red >= DARK_RED_MIN_RED and red - max(green, blue) >= max(
            DARK_RED_MIN_DOMINANCE, red // DARK_RED_DOMINANCE_DIVISOR
        ):
            return RED
        return BLACK
    wall_l, wall_a, wall_b = wall_lab if wall_lab is not None else DEFAULT_WALL_LAB
    delta_a, delta_b = a - wall_a, b - wall_b
    # Compare dark samples with the local wall to distinguish black from shadowed colors.
    if wall_lab is not None:
        chroma_sq = delta_a * delta_a + delta_b * delta_b
        # Colorless dark gray is black.
        if (
            lightness <= GRAY_BLACK_LIGHTNESS_RATIO * wall_l
            and chroma_sq <= GRAY_BLACK_MAX_CHROMA_SQ
        ):
            return BLACK
        # Red and blue hues can indicate a colored ring in shadow.
        if (
            lightness <= SHADOW_BLACK_LIGHTNESS_RATIO * wall_l
            and chroma_sq <= PALE_MAX_BLACK_CHROMA**2
        ):
            hue_deg = math.degrees(math.atan2(delta_b, delta_a))
            if not SHADOW_HUE_MIN_DEG <= hue_deg < SHADOW_HUE_MAX_DEG:
                return BLACK
    if a >= RED_MIN_A and b >= RED_MIN_B:
        return RED
    # Washed-out red looks pink: less a, little b, still clearly red-dominant.
    if a >= PINK_RED_MIN_A and b >= PINK_RED_MIN_B and a >= b + PINK_RED_MIN_A_OVER_B:
        return RED
    if (
        lightness >= YELLOW_MIN_LIGHTNESS
        and YELLOW_MIN_A <= a <= YELLOW_MAX_A
        and b >= YELLOW_MIN_B
    ):
        return YELLOW
    if b <= BLUE_MAX_B:
        return BLUE
    # Cyan can have less blue than green under warm light.
    if a <= CYAN_MAX_A and b <= CYAN_MAX_B:
        red, green, blue = rgb
        if (
            blue * CYAN_BLUE_WEIGHT >= green * CYAN_GREEN_WEIGHT
            and min(green, blue) - red >= CYAN_MIN_RED_GAP
        ):
            return BLUE
    if a <= GREEN_MAX_A and b >= GREEN_MIN_B and (a <= GREEN_SATURATED_MAX_A or b < GREEN_MAX_B):
        return GREEN
    # Compare pale yellow against the local background to avoid warm-wall false positives.
    if (
        wall_lab is not None
        and lightness >= PALE_YELLOW_MIN_LIGHTNESS
        and PALE_YELLOW_MIN_A <= a <= PALE_YELLOW_MAX_A
        and b >= PALE_YELLOW_MIN_B
    ):
        red, green, blue = rgb
        if (
            b - wall_b >= PALE_YELLOW_MIN_B_OVER_WALL
            and min(red, green) - blue >= PALE_YELLOW_MIN_RG_OVER_B
        ):
            return YELLOW
    # Compare pale hues with the local wall color.
    if delta_a * delta_a + delta_b * delta_b < PALE_MIN_CHROMA**2:
        return UNKNOWN
    hue_deg = math.degrees(math.atan2(delta_b, delta_a))
    if HUE_RED_MIN_DEG <= hue_deg < HUE_RED_MAX_DEG:
        return RED
    if HUE_BLUE_MIN_DEG <= hue_deg < HUE_BLUE_MAX_DEG:
        return BLUE
    # Yellow and green overlap in lightness in shadow, so hue decides.
    return YELLOW if HUE_YELLOW_MIN_DEG <= hue_deg < HUE_YELLOW_MAX_DEG else GREEN


# Wall pixels are light and nearly colorless.
def is_wall(lab):
    lightness, a, b = lab
    return lightness >= WALL_MIN_LIGHTNESS and a * a + b * b <= WALL_MAX_CHROMA * WALL_MAX_CHROMA


# Median (lightness, a, b) of the wall just outside the target, or None.
def estimate_background(img, rgb_to_lab, outline):
    x, y, radius_x, radius_y = outline
    values = []
    for direction in range(0, ANGLE_COUNT, ANGLE_COUNT // 4):
        dx, dy = SAMPLE_OFFSETS[OUTER_EDGE_BAND_INDEX][direction]
        px = x + ((dx * radius_x + OFFSET_HALF) >> OFFSET_FIXED_POINT_BITS)
        py = y + ((dy * radius_y + OFFSET_HALF) >> OFFSET_FIXED_POINT_BITS)
        lab = rgb_to_lab(img.get_pixel((px, py)))
        if is_wall(lab):
            values.append(lab)
    if len(values) < 2:
        return None
    middle = len(values) // 2
    return tuple(sorted(v[i] for v in values)[middle] for i in range(3))


# Read ring color indices from the center outward, or return None.
def read_rings(img, rgb_to_lab, outline):
    x, y, radius_x, radius_y = outline
    get_pixel = img.get_pixel
    wall_lab = estimate_background(img, rgb_to_lab, outline)
    ring_colors = []
    for band_offsets in SAMPLE_OFFSETS[:-1]:
        ring_votes = [0] * len(TARGET_COLOR_NAMES)
        for dx, dy in band_offsets:
            px = x + ((dx * radius_x + OFFSET_HALF) >> OFFSET_FIXED_POINT_BITS)
            py = y + ((dy * radius_y + OFFSET_HALF) >> OFFSET_FIXED_POINT_BITS)
            pixel = get_pixel((px, py))
            index = color_index(rgb_to_lab(pixel), pixel, wall_lab)
            if index == UNKNOWN:
                continue
            ring_votes[index] += 1
        sorted_votes = sorted(ring_votes[1:], reverse=True)
        # A glare removes samples; a clear lead prevents an ambiguous color becoming a vote.
        if sorted_votes[0] < RING_MIN_VOTES or sorted_votes[0] - sorted_votes[1] < RING_MIN_LEAD:
            return None
        ring_colors.append(ring_votes.index(sorted_votes[0]))
    # All five rings the same color is rejected: no distinct ring pattern.
    return tuple(ring_colors) if ring_colors.count(ring_colors[0]) < len(ring_colors) else None


def has_ring_transitions(img, rgb_to_lab, outline, ring_colors):
    x, y, radius_x, radius_y = outline
    get_pixel = img.get_pixel
    wall_lab = estimate_background(img, rgb_to_lab, outline)
    for index, band_offsets in enumerate(TRANSITION_OFFSETS):
        inner_color, outer_color = ring_colors[index], ring_colors[index + 1]
        if inner_color == outer_color:
            continue
        votes = 0
        for inner_dx, inner_dy, outer_dx, outer_dy in band_offsets:
            inner = get_pixel(
                (
                    x + ((inner_dx * radius_x + OFFSET_HALF) >> OFFSET_FIXED_POINT_BITS),
                    y + ((inner_dy * radius_y + OFFSET_HALF) >> OFFSET_FIXED_POINT_BITS),
                )
            )
            if color_index(rgb_to_lab(inner), inner, wall_lab) != inner_color:
                continue
            outer = get_pixel(
                (
                    x + ((outer_dx * radius_x + OFFSET_HALF) >> OFFSET_FIXED_POINT_BITS),
                    y + ((outer_dy * radius_y + OFFSET_HALF) >> OFFSET_FIXED_POINT_BITS),
                )
            )
            if color_index(rgb_to_lab(outer), outer, wall_lab) == outer_color:
                votes += 1
                if votes == TRANSITION_MIN_VOTES:
                    break
        else:
            return False
    return True


def valid_target_total(total):
    return TARGET_MIN_TOTAL <= total <= TARGET_MAX_TOTAL


def valid_rings(ring_colors):
    return ring_colors is not None and valid_target_total(
        sum(TARGET_COLOR_VALUES[color] for color in ring_colors)
    )
