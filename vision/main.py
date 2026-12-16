def run_camera():
    import gc
    import sys
    import pyb
    import csi
    import image
    import time

    VISION_DIR = '/flash/vision'
    sys.path.insert(0, VISION_DIR)
    from config import (
        TARGET_FPS,
        HOUGH_INTERVAL_FRAMES,
        TRACK_REFRESH_INTERVAL_FRAMES,
        OUTLINE_MIN_VOTES,
        COLOR_ERROR_FRAMES,
        ROTATE_180,
        SHOW_FACES,
        PRINT_IDE,
        PRINT_CAMERA_SETTINGS,
        USE_CAMERA_BRIGHTNESS_SETTINGS,
        BRIGHTNESS,
        EXPOSURE_US,
        GAIN_DB,
        CAMERA_SETTLE_MS,
        STATUS_LED,
        STARTUP_BLINK_COUNT,
        STARTUP_BLINK_MS,
        OUTLINE_DOWNSCALE_FIRST,
        OUTLINE_DOWNSCALE_FALLBACK,
        FACE_SCAN_INTERVAL_FRAMES,
        FACE_CONFIRM_DETECTIONS,
    )
    from smiley_detection import detect_faces, draw_faces
    from communication import VisionReporter
    from target_color import read_rings, valid_rings
    from target_outline import outline_votes, find_target, find_outline, outlines_near
    from target_confirm import Confirmation, draw_target

    def initialize_camera():
        camera = csi.CSI()
        camera.reset()
        camera.hmirror(ROTATE_180)
        camera.vflip(ROTATE_180)
        camera.pixformat(csi.RGB565)
        camera.framesize(csi.QVGA)
        camera.framerate(TARGET_FPS)
        camera.snapshot(time=CAMERA_SETTLE_MS)
        if USE_CAMERA_BRIGHTNESS_SETTINGS:
            if EXPOSURE_US is not None:
                camera.auto_exposure(False, exposure_us=EXPOSURE_US)
            if GAIN_DB is not None:
                camera.auto_gain(False, gain_db=GAIN_DB)
            if BRIGHTNESS is not None:
                if not camera.brightness(BRIGHTNESS):
                    raise ValueError('Camera rejected BRIGHTNESS=%d' % BRIGHTNESS)
        camera.snapshot(time=CAMERA_SETTLE_MS)
        return camera

    camera = initialize_camera()
    rgb_to_lab = image.rgb_to_lab
    clock = time.clock()
    confirmation = Confirmation()
    reporter = VisionReporter()
    outline_downscale_divisor = OUTLINE_DOWNSCALE_FIRST
    outline_hint_px = None
    faces = ()
    last_face_labels = ()
    candidate_face_labels = ()
    consecutive_face_detections = 0
    report_state = ReportState()
    frame_phase = 0
    led = pyb.LED(STATUS_LED)
    for _ in range(STARTUP_BLINK_COUNT):
        led.on()
        time.sleep_ms(STARTUP_BLINK_MS)
        led.off()
        time.sleep_ms(STARTUP_BLINK_MS)

    if PRINT_IDE:
        print("Camera ready")
        if PRINT_CAMERA_SETTINGS:
            print("Exposure: %d us, gain: %.1f dB" % (camera.exposure_us(), camera.gain_db()))

    while True:
        clock.tick()
        reporter.flush()
        img = camera.snapshot()
        refresh_outline = frame_phase == 0 or (
            confirmation.ring_colors is None and frame_phase == HOUGH_INTERVAL_FRAMES
        )
        # Give target refresh priority without shifting the face scan schedule.
        scan_faces = (
            not refresh_outline
            and frame_phase % FACE_SCAN_INTERVAL_FRAMES == FACE_SCAN_INTERVAL_FRAMES - 1
        )
        frame_phase = (frame_phase + 1) % TRACK_REFRESH_INTERVAL_FRAMES

        # Reuse previous geometry only when it still matches the current frame.
        result = None
        if (
            outline_hint_px is not None
            and outline_votes(img, rgb_to_lab, outline_hint_px, stop_at_minimum=True)
            >= OUTLINE_MIN_VOTES
        ):
            result = outline_hint_px, read_rings(img, rgb_to_lab, outline_hint_px)

        if not scan_faces and (refresh_outline or result is None):
            candidate = find_target(
                img, rgb_to_lab, outline_hint_px if result is not None else None
            )
            if candidate is not None and (
                result is None or candidate[1] is not None or result[1] is None
            ):
                result = candidate

        # An invalid sum can indicate an inner ring was mistaken for the outer edge.
        if (
            refresh_outline
            and outline_downscale_divisor
            and (result is None or not valid_rings(result[1]))
        ):
            try:
                try:
                    candidate = find_outline(img, rgb_to_lab, outline_downscale_divisor)
                except MemoryError:
                    gc.collect()
                    candidate = find_outline(img, rgb_to_lab, outline_downscale_divisor)
                if candidate is not None and (
                    result is None
                    or valid_rings(candidate[1])
                    or (result[1] is None and candidate[1] is not None)
                ):
                    result = candidate
            except MemoryError:
                if outline_downscale_divisor == OUTLINE_DOWNSCALE_FIRST:
                    outline_downscale_divisor = OUTLINE_DOWNSCALE_FALLBACK
                else:
                    outline_downscale_divisor = 0
                if not outline_downscale_divisor and PRINT_IDE:
                    print("Target: out of memory for circle search; using color search only.")

        if scan_faces:
            # Analyze faces in a grayscale.
            faces = tuple(detect_faces(img.to_grayscale(copy=True)))
            face_labels = tuple(face[4] for face in faces)
            candidate_face_labels, consecutive_face_detections = confirm_face_labels(
                face_labels,
                candidate_face_labels,
                consecutive_face_detections,
                FACE_CONFIRM_DETECTIONS,
            )
            if not face_labels:
                last_face_labels = ()
            elif (
                consecutive_face_detections >= FACE_CONFIRM_DETECTIONS
                and face_labels != last_face_labels
            ):
                for label in face_labels:
                    reporter.face(label)
                last_face_labels = face_labels

        current_outline = result[0] if result is not None else None
        if current_outline is not None and (
            outline_hint_px is None or not outlines_near(current_outline, outline_hint_px)
        ):
            report_state.reset()
        winner = confirmation.update(result, img, rgb_to_lab, refresh_outline)
        outline_hint_px = confirmation.outline
        if outline_hint_px is None:
            report_state.reset()
        confirmed = winner is not None
        provisional = confirmation.provisional_reading()
        if provisional is not None and provisional != report_state.last_provisional_rings:
            reporter.target(provisional, provisional=True)
            report_state.last_provisional_rings = provisional

        # Keep showing a provisional or last-known reading while the target is briefly lost.
        retained = provisional is not None or bool(
            confirmation.missed_frames and confirmation.ring_colors is not None
        )

        if result is not None:
            current_outline = confirmation.outline or current_outline
            if confirmed:
                result = current_outline, winner
                report_state.unreadable_frames = 0
                report_state.color_error = False
                if winner != report_state.last_target_rings:
                    reporter.target(winner)
                    report_state.last_target_rings = winner
            elif retained:
                result = current_outline, provisional or confirmation.ring_colors
                report_state.color_error = False
            else:
                report_state.unreadable_frames = (
                    0
                    if confirmation.readable
                    else min(report_state.unreadable_frames + 1, COLOR_ERROR_FRAMES)
                )
                report_state.color_error = (
                    report_state.color_error or report_state.unreadable_frames >= COLOR_ERROR_FRAMES
                )
                if not confirmation.readable:
                    result = current_outline, None
            draw_target(img, result, confirmed, report_state.color_error)

        # Keep face overlays visible between face scans.
        if SHOW_FACES:
            draw_faces(img, faces)


class ReportState:
    def __init__(self):
        self.reset()

    def reset(self):
        self.unreadable_frames = 0
        self.color_error = False
        self.last_target_rings = None
        self.last_provisional_rings = None


def confirm_face_labels(labels, previous_labels, consecutive_detections, required_detections):
    if not labels:
        return (), 0
    if labels != previous_labels:
        return labels, 1
    return labels, min(consecutive_detections + 1, required_detections)


if __name__ == "__main__":
    run_camera()
