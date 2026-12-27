"""Screen layout and touch handling. Only things that changed get redrawn."""
from time import ticks_ms, ticks_diff

SPEED_BAR_MAX = 50      # km/h for a full bar
HOLD_TO_OFF_MS = 1000


class UI:
    def __init__(self, tft, comms):
        self.tft = tft
        self.comms = comms
        self.left = tft.left
        self.right = tft.right

        # Palette (change colours here)
        self.bg = tft.black
        self.fg = tft.white
        self.good = tft.light_green
        self.warn = tft.red
        self.faded = tft.faded

        self.cache = {}
        self.bar_width = 0

        self.timer_running = False
        self.timer_total = 0        # ms from earlier runs
        self.timer_start = 0

        self.touching = False
        self.active = None          # button under the finger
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

    def button(self, name, pressed=False):
        x, y, w, h = self.buttons[name]
        if name == "go":
            label = "Pause" if self.timer_running else "Start"
            color = self.warn if self.timer_running else self.good
        elif name == "reset":
            label, color = "Reset", self.good
        else:
            label, color = "Power off", self.warn
        if pressed:
            color = self.fg
        self.right.fill_rect(x, y, w, h, color)
        self.text(self.right, self.tft.small_font, label,
                  x + (w - 16 * len(label)) // 2, y + (h - 30) // 2,
                  self.bg, color)

    # ---------- screens ----------
    def draw_static(self):
        self.tft.fill_all(self.bg)
        self.cache = {}
        self.bar_width = 0

        self.text(self.left, self.tft.font, "km/h", 12, 180)
        self.left.fill_rect(10, 270, 220, 2, self.fg)
        self.text(self.left, self.tft.small_font, "0", 10, 278)
        self.text(self.left, self.tft.small_font, str(SPEED_BAR_MAX), 198, 278)

        self.right.fill_rect(8, 98, 224, 2, self.fg)
        self.text(self.right, self.tft.small_font, "Ride time", 48, 108)
        self.text(self.right, self.tft.small_font, "Turns", 8, 186)
        for name in self.buttons:
            self.button(name)

    def show_speed(self, kmh):
        if kmh < 3:             # hide GPS drift when standing still
            kmh = 0
        tenths = min(int(round(kmh * 10)), 999)
        whole = tenths // 10

        if self.changed("whole", whole):
            font = self.tft.speed_font
            tens, ones = divmod(whole, 10)
            # a faded leading zero keeps single digits balanced
            if self.changed("tens", tens):
                self.text(self.left, font, str(tens), 10, 24,
                          self.fg if tens else self.faded)
            if self.changed("ones", ones):
                self.text(self.left, font, str(ones), 120, 24)
        if self.changed("tenth", tenths % 10):
            self.text(self.left, self.tft.font, ".%d" % (tenths % 10), 180, 180)

        # bar: only paint the part that grew or shrank
        width = min(220, int(220 * kmh / SPEED_BAR_MAX))
        if width > self.bar_width:
            self.left.fill_rect(10 + self.bar_width, 242, width - self.bar_width, 26, self.good)
        elif width < self.bar_width:
            self.left.fill_rect(10 + width, 242, self.bar_width - width, 26, self.bg)
        self.bar_width = width

    def show_status(self, gps, battery):
        fix = gps.lock
        label = "GPS %d" % gps.gps.satellites_in_use if fix else "No GPS"
        if self.changed("gps", label):
            self.text(self.right, self.tft.small_font, "%-6s" % label, 8, 8,
                      self.good if fix else self.warn)
        if self.changed("battery", battery):
            known = battery >= 0
            label = "%d%%" % battery if known else "--%"
            self.text(self.right, self.tft.small_font, "%4s" % label, 168, 8,
                      self.warn if known and battery < 30 else self.good)
        t = gps.gps.timestamp
        clock = "%02d:%02d" % (t[0], t[1])
        if self.changed("clock", clock):
            self.text(self.right, self.tft.font, clock, 60, 48)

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
                self.right.fill_rect(0, 140, 240, 43, self.bg)
            self.text(self.right, self.tft.font, timer, (240 - 24 * len(timer)) // 2, 140)
        if self.changed("turns", rotations):
            self.text(self.right, self.tft.small_font, "%5d" % rotations, 152, 186)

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
            width = min(w, w * held // HOLD_TO_OFF_MS)
            if width > self.hold_width:
                self.right.fill_rect(bx + self.hold_width, by + h - 6, width - self.hold_width, 6, self.bg)
                self.hold_width = width
            if held >= HOLD_TO_OFF_MS:
                return True

        self.touching = bool(touched)
        return False
