"""Screen layout and touch handling. Only things that changed get redrawn."""
from math import sin, cos, radians
from time import ticks_ms, ticks_diff
import tft.ui_big as BIG
import tft.ui_mid as MID
import tft.ui_text as TXT

SPEED_MAX = 56          # km/h with every dot lit
HOLD_TO_OFF_MS = 1000
DOTS = 28


def rgb(r, g, b):
    return (r & 0xF8) << 8 | (g & 0xFC) << 3 | b >> 3


CARD = rgb(28, 34, 48)
TRACK = rgb(42, 50, 68)
MUTED = rgb(132, 144, 166)
MINT = rgb(30, 244, 90)
AMBER = rgb(255, 190, 70)
CORAL = rgb(255, 92, 96)
FG    = rgb(230, 255, 210)


def mix(a, b, t):
    return rgb(*[int(p + (q - p) * t) for p, q in zip(a, b)])


def dot_colour(i):
    t = i / (DOTS - 1)
    if t < 0.5:
        return mix((70, 224, 170), (255, 190, 70), t * 2)
    return mix((255, 190, 70), (255, 92, 96), t * 2 - 1)


def width(font, s):
    return sum(font.WIDTHS[font.MAP.index(c)] for c in s)


def round_rect(screen, x, y, w, h, r, colour):
    screen.fill_rect(x, y + r, w, h - 2 * r, colour)
    for row in range(r):
        inset = r - int((r * r - (r - row - 0.5) ** 2) ** 0.5 + 0.5)
        screen.fill_rect(x + inset, y + row, w - 2 * inset, 1, colour)
        screen.fill_rect(x + inset, y + h - 1 - row, w - 2 * inset, 1, colour)


class UI:
    def __init__(self, tft, comms):
        self.tft = tft
        self.comms = comms
        self.left = tft.left
        self.right = tft.right
        self.bg = tft.black
        self.fg = FG

        # dot centres along a 270 degree arc
        self.dots = []
        for i in range(DOTS):
            a = radians(225 + 270 * i / (DOTS - 1))
            self.dots.append((int(120.5 + 109 * sin(a)), int(128.5 - 109 * cos(a))))

        self.cache = {}
        self.lit = 0
        self.top = 0

        self.timer_running = False
        self.timer_total = 0
        self.timer_start = 0

        self.touching = False
        self.active = None
        self.press_start = 0
        self.hold_width = 0

        #            x    y    w    h
        self.buttons = {
            "go":    (8,   222, 108, 44),
            "reset": (124, 222, 108, 44),
            "off":   (8,   274, 224, 40),
        }

    # ---------- drawing helpers ----------
    def changed(self, key, value):
        if self.cache.get(key) == value:
            return False
        self.cache[key] = value
        return True

    def text(self, screen, font, s, x, y, fg=None, bg=None):
        screen.write(font, s, x, y,
                     self.fg if fg is None else fg,
                     self.bg if bg is None else bg)

    def centred(self, screen, font, s, cx, y, fg=None, bg=None):
        self.text(screen, font, s, cx - width(font, s) // 2, y, fg, bg)

    def button(self, name, pressed=False):
        x, y, w, h = self.buttons[name]
        if name == "go":
            label = "Pause" if self.timer_running else "Start"
            fill, ink = AMBER if self.timer_running else MINT, self.bg
        elif name == "reset":
            label, fill, ink = "Reset", CARD, self.fg
        else:
            label, fill, ink = "Hold to power off", CARD, CORAL
        if pressed:
            fill, ink = self.fg, self.bg
        round_rect(self.right, x, y, w, h, 14, fill)
        self.centred(self.right, TXT, label, x + w // 2, y + (h - TXT.HEIGHT) // 2, ink, fill)

    def dot(self, i, colour):
        x, y = self.dots[i]
        round_rect(self.left, x - 6, y - 6, 13, 13, 6, colour)

    # ---------- screens ----------
    def draw_static(self):
        self.tft.fill_all(self.bg)
        self.cache = {}
        self.lit = 0

        for i in range(DOTS):
            self.dot(i, TRACK)
        round_rect(self.left, 8, 248, 224, 64, 16, CARD)
        self.text(self.left, TXT, "Top", 24, 268, MUTED, CARD)

        round_rect(self.right, 8, 100, 224, 112, 16, CARD)
        self.centred(self.right, TXT, "Ride time", 120, 109, MUTED, CARD)
        self.text(self.right, TXT, "Wheel turns", 22, 184, MUTED, CARD)
        for name in self.buttons:
            self.button(name)

    def show_speed(self, kmh):
        if kmh < 1:             # hide GPS drift when standing still
            kmh = 0
        tenths = min(int(round(kmh * 10)), 999)
        tens, ones = divmod(tenths // 10, 10)
        y = 128 - BIG.HEIGHT // 2 - 8

        # fixed cells with a 6 px gap, so the digits can never overlap
        if self.changed("tens", tens):
            self.text(self.left, BIG, str(tens), 121 - BIG.MAX_WIDTH, y)
        if self.changed("ones", ones):
            self.text(self.left, BIG, str(ones), 119, y)
        if self.changed("tenth", tenths % 10):
            self.centred(self.left, TXT, " .%d km/h " % (tenths % 10), 120, 184, MUTED)

        # only repaint the dots that changed
        lit = min(DOTS, int(DOTS * kmh / SPEED_MAX + 0.5))
        for i in range(self.lit, lit):
            self.dot(i, dot_colour(i))
        for i in range(lit, self.lit):
            self.dot(i, TRACK)
        self.lit = lit

        self.top = max(self.top, tenths)
        if self.changed("top", self.top):
            s = "%d.%d" % divmod(self.top, 10)
            self.left.fill_rect(130, 262, 90, MID.HEIGHT, CARD)
            self.text(self.left, MID, s, 218 - width(MID, s), 262, self.fg, CARD)

    def show_status(self, gps, battery):
        fix = bool(gps.lock)
        label = "%d sats" % gps.gps.satellites_in_use if fix else "No GPS"
        if self.changed("gps", label):
            self.right.fill_rect(8, 8, 130, 26, self.bg)
            round_rect(self.right, 12, 15, 10, 10, 5, MINT if fix else CORAL)
            self.text(self.right, TXT, label, 30, 20 - TXT.HEIGHT // 2, MUTED)

        if self.changed("battery", battery):
            known = battery >= 0
            colour = CORAL if known and battery < 30 else MINT
            self.right.fill_rect(130, 8, 110, 26, self.bg)
            # battery icon
            round_rect(self.right, 188, 11, 40, 19, 4, MUTED)
            self.right.fill_rect(228, 17, 3, 7, MUTED)
            self.right.fill_rect(190, 13, 36, 15, self.bg)
            if known:
                self.right.fill_rect(192, 15, max(2, 32 * min(battery, 100) // 100), 11, colour)
            s = "%d%%" % battery if known else "--"
            self.text(self.right, TXT, s, 180 - width(TXT, s), 20 - TXT.HEIGHT // 2, MUTED)

        t = gps.gps.timestamp
        t_hrs = t[0]%12 or 12
        
        clock = "%02d:%02d" % (t_hrs, t[1])#"pm" if t[0] > 11 else "am")
        if self.changed("clock", clock):
            self.centred(self.right, MID, clock, 120, 50)

    def show_ride(self, rotations):
        ms = self.timer_total
        if self.timer_running:
            ms += ticks_diff(ticks_ms(), self.timer_start)
        s = ms // 1000
        if s >= 3600:
            timer = "%d:%02d:%02d" % (s // 3600, s // 60 % 60, s % 60)
        else:
            timer = "%02d:%02d" % (s // 60, s % 60)
        if self.changed("timer", timer):
            if self.changed("timer_len", len(timer)):
                self.right.fill_rect(16, 137, 208, MID.HEIGHT, CARD)
            self.centred(self.right, MID, timer, 120, 137, self.fg, CARD)
        if self.changed("turns", rotations):
            n = str(rotations)
            self.right.fill_rect(150, 184, 70, TXT.HEIGHT, CARD)
            self.text(self.right, TXT, n, 218 - width(TXT, n), 184, self.fg, CARD)

# ---------- touch ----------
    def hit(self, x, y):
        for name, (bx, by, w, h) in self.buttons.items():
            if bx <= x < bx + w and by <= y < by + h:
                return name
        return None

    def poll_touch(self):
        """Call often. Returns True when power off has been held long enough."""
        self.comms.get_touch()
        x, y, touched = self.comms.touch_pos
        under = self.hit(x, y) if touched else None
        now = ticks_ms()

        if touched and not self.touching and under:
            # finger down: react straight away
            self.active = under
            self.press_start = now
            self.hold_width = 0
            self.button(under, pressed=True)
            if under == "go":
                if self.timer_running:
                    self.timer_total += ticks_diff(now, self.timer_start)
                else:
                    self.timer_start = now
                self.timer_running = not self.timer_running
            elif under == "reset":
                self.timer_total = 0
                self.timer_start = now
        elif self.active and under != self.active:
            # finger lifted or slid away
            self.button(self.active)
            self.active = None
        elif self.active == "off":
            held = ticks_diff(now, self.press_start)
            bx, by, w, h = self.buttons["off"]
            width = min(w - 32, (w - 32) * held // HOLD_TO_OFF_MS)
            if width > self.hold_width:
                self.right.fill_rect(bx + 16 + self.hold_width, by + h - 6, width - self.hold_width, 4, CORAL)
                self.hold_width = width
            if held >= HOLD_TO_OFF_MS:
                return True

        self.touching = bool(touched)
        return False
