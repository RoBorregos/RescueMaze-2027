# Target confirmation: vote over recent readings and draw the target.
from config import PROVISIONAL_MAX_SAMPLES, PROVISIONAL_READ_WAIT_FRAMES, CENTER_CROSS_SIZE
from config import EARLY_VOTE_MIN_SAMPLES, OUTLINE_CONFIRMED_COLOR, OUTLINE_PENDING_COLOR
from config import OUTLINE_THICKNESS, OVERLAY_COLORS, SHOW_TARGET_COLORS, SHOW_TARGET_OUTLINE
from config import SWATCH_H, SWATCH_STEP, SWATCH_W, SWATCH_X, SWATCH_Y, TARGET_HOLD_MISSED_FRAMES
from config import TARGET_MAX_VOTE_WINDOW_FRAMES, TARGET_VOTE_WINDOW_FRAMES, VERIFIED_VOTES_REQUIRED
from config import VOTE_MIN_LEAD
from target_color import valid_rings
from target_outline import outlines_near, validate_ring_geometry


def majority_rings(samples, trusted_ring_colors, minimum_votes=0):
    counts = {}
    verified_counts = {}
    for ring_colors, verified in samples:
        if ring_colors is not None:
            counts[ring_colors] = counts.get(ring_colors, 0) + 1
            if verified:
                verified_counts[ring_colors] = verified_counts.get(ring_colors, 0) + 1

    winner = None
    best = runner_up = 0
    for ring_colors, count in counts.items():
        if count > best:
            winner, best, runner_up = ring_colors, count, best
        elif count > runner_up:
            runner_up = count

    if best < minimum_votes or best * 2 <= len(samples) or best - runner_up < VOTE_MIN_LEAD:
        return None
    if winner != trusted_ring_colors and verified_counts.get(winner, 0) < VERIFIED_VOTES_REQUIRED:
        return None
    return winner


class Confirmation:
    def __init__(self):
        self.reset()

    def reset(self):
        self.outline = None
        self.ring_colors = None
        self.vote_samples = []
        self.vote_window_frames = TARGET_VOTE_WINDOW_FRAMES
        self.readable = False
        self.missed_frames = 0

    def miss(self, visible):
        self.readable = False
        if self.outline is None:
            return
        self.missed_frames += 1
        if self.missed_frames > TARGET_HOLD_MISSED_FRAMES:
            outline = self.outline if visible else None
            self.reset()
            self.outline = outline

    def provisional_reading(self):
        if self.missed_frames < PROVISIONAL_READ_WAIT_FRAMES or self.ring_colors is not None:
            return None
        if not 1 <= len(self.vote_samples) <= PROVISIONAL_MAX_SAMPLES:
            return None
        first = self.vote_samples[0][0]
        if all(verified and ring_colors == first for ring_colors, verified in self.vote_samples):
            return first
        return None

    def update(self, result, img, rgb_to_lab, refresh_outline):
        if result is None:
            self.miss(visible=False)
            return None

        outline, ring_colors = result
        if not valid_rings(ring_colors):
            # A sum outside the valid range is discarded and never confirmed.
            ring_colors = None
        if self.outline is not None and not outlines_near(outline, self.outline):
            self.reset()
        self.outline = outline

        verified = False
        if ring_colors is not None and (ring_colors != self.ring_colors or refresh_outline):
            verified_outline = validate_ring_geometry(img, rgb_to_lab, outline, ring_colors)
            if verified_outline is not None:
                self.outline = verified_outline
                verified = True
            else:
                if ring_colors == self.ring_colors:
                    self.vote_samples = []
                    self.ring_colors = None
                    self.vote_window_frames = TARGET_VOTE_WINDOW_FRAMES
                ring_colors = None
        if ring_colors is None:
            # Missed frames neither vote nor discard recent evidence.
            self.miss(visible=True)
            return None
        self.readable = True
        self.missed_frames = 0
        self.vote_samples.append((ring_colors, verified))
        if len(self.vote_samples) > TARGET_MAX_VOTE_WINDOW_FRAMES:
            del self.vote_samples[0]
        if len(self.vote_samples) < self.vote_window_frames:
            if (
                self.vote_window_frames == TARGET_VOTE_WINDOW_FRAMES
                and len(self.vote_samples) >= EARLY_VOTE_MIN_SAMPLES
            ):
                self.ring_colors = majority_rings(
                    self.vote_samples, self.ring_colors, EARLY_VOTE_MIN_SAMPLES
                )
                return self.ring_colors
            return None

        winner = majority_rings(self.vote_samples[-TARGET_VOTE_WINDOW_FRAMES:], self.ring_colors)
        if winner is not None:
            if self.vote_window_frames != TARGET_VOTE_WINDOW_FRAMES:
                self.vote_samples = self.vote_samples[-TARGET_VOTE_WINDOW_FRAMES:]
            self.vote_window_frames = TARGET_VOTE_WINDOW_FRAMES
        elif self.vote_window_frames > TARGET_VOTE_WINDOW_FRAMES:
            winner = majority_rings(self.vote_samples[-self.vote_window_frames :], self.ring_colors)
        if winner is None:
            self.vote_window_frames = min(
                self.vote_window_frames + 1, TARGET_MAX_VOTE_WINDOW_FRAMES
            )
        self.ring_colors = winner
        return winner


def draw_target(img, result, confirmed, color_error):
    (x, y, radius_x, radius_y), ring_colors = result
    outline_color = OUTLINE_CONFIRMED_COLOR if confirmed else OUTLINE_PENDING_COLOR
    if SHOW_TARGET_OUTLINE:
        img.draw_ellipse(
            (x, y, radius_x, radius_y, 0), color=outline_color, thickness=OUTLINE_THICKNESS
        )
        img.draw_cross((x, y), color=outline_color, size=CENTER_CROSS_SIZE)
    if SHOW_TARGET_COLORS and ring_colors is not None and not color_error:
        for index, color in enumerate(ring_colors):
            img.draw_rectangle(
                (SWATCH_X + index * SWATCH_STEP, SWATCH_Y, SWATCH_W, SWATCH_H),
                color=OVERLAY_COLORS[color],
                fill=True,
            )
