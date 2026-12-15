from config import (
    TARGET_COLOR_NAMES, UART_BUS, UART_BAUDRATE, TARGET_COLOR_VALUES, PRINT_IDE,
    PROVISIONAL_OFFSET, LABEL_KITS, UNHARMED, STABLE, HARMED,
)
from target_color import valid_target_total

# UART codes: 0-2 kits, 3-5 provisional kits 0-2. Invalid targets are never sent.
class VisionReporter:
    def __init__(self, uart=None):
        self.pending_text = ""
        if uart is not None:
            self.uart = uart
        elif UART_BUS is None:
            self.uart = None
            if PRINT_IDE:
                print("UART disabled: set UART_BUS in config.py.")
        else:
            from pyb import UART
            self.uart = UART(UART_BUS, UART_BAUDRATE, timeout=0)

    def flush(self):
        if self.uart is None or not self.pending_text:
            return
        written = self.uart.write(self.pending_text)
        if written:
            self.pending_text = self.pending_text[written:]

    def send(self, kit_count, kind, state, provisional=False, detail=""):
        uart_code = kit_count + PROVISIONAL_OFFSET if provisional else kit_count
        message = "%d\n" % uart_code
        if self.uart is not None:
            self.pending_text += message
            self.flush()
        if PRINT_IDE:
            suffix = (", provisional" if provisional else "") + detail
            print("%s: %s, %d %s%s" % (kind, state, kit_count,
                "kit" if kit_count == 1 else "kits", suffix))

    def face(self, label):
        kit_count = LABEL_KITS.get(label)
        if kit_count is not None:
            self.send(kit_count, "Face", label)

    def target(self, ring_colors, provisional=False):
        ring_sum = sum(TARGET_COLOR_VALUES[color] for color in ring_colors)
        if not valid_target_total(ring_sum):
            return
        states = (UNHARMED, STABLE, HARMED)
        # Outside to center, same order as the target label.
        colors = " ".join(TARGET_COLOR_NAMES[color] for color in reversed(ring_colors))
        self.send(ring_sum, "Target", states[ring_sum],
            provisional, " | %s | SUM %+d" % (colors, ring_sum))
