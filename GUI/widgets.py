"""Pure-Python Qt custom scientific widgets for MultiMoVR.

Replaces obsolete C++ plugins (``PyQt4.Qwt5.QwtCompass``, ``PyKDE4.kdeui.KLed``,
and ``qrangeslider.QRangeSlider``) with crisp, anti-aliased ``QPainter`` widgets
requiring zero compiled C++ extensions.
"""

from __future__ import annotations

import math
from typing import Tuple

from GUI.qt_compat import QtCore, QtGui, QtWidgets, Signal


def _draw_needle(
    painter: QtGui.QPainter,
    center: QtCore.QPointF,
    screen_angle_deg: float,
    tip_radius: float,
    tail_radius: float,
    half_width: float,
    color: QtGui.QColor,
    outline: QtGui.QColor | None = None,
) -> None:
    """Draw a crisp tapered compass needle pointing toward ``screen_angle_deg``."""
    rad = math.radians(screen_angle_deg)
    perp = rad + math.pi / 2.0

    tip = QtCore.QPointF(
        center.x() + math.cos(rad) * tip_radius,
        center.y() + math.sin(rad) * tip_radius,
    )
    tail = QtCore.QPointF(
        center.x() - math.cos(rad) * tail_radius,
        center.y() - math.sin(rad) * tail_radius,
    )
    left = QtCore.QPointF(
        center.x() + math.cos(perp) * half_width,
        center.y() + math.sin(perp) * half_width,
    )
    right = QtCore.QPointF(
        center.x() - math.cos(perp) * half_width,
        center.y() - math.sin(perp) * half_width,
    )

    poly = QtGui.QPolygonF([tip, left, tail, right])
    painter.save()
    pen_color = outline if outline is not None else color.darker(150)
    painter.setPen(QtGui.QPen(pen_color, 1.2))
    painter.setBrush(QtGui.QBrush(color))
    painter.drawPolygon(poly)
    painter.restore()


class CompassWidget(QtWidgets.QWidget):
    """Single-needle scientific compass dial (drop-in replacement for QwtCompass)."""

    valueChanged = Signal(float)

    def __init__(
        self,
        parent: QtWidgets.QWidget | None = None,
        label: str = "Servo",
        accent_color: str = "#38bdf8",
    ) -> None:
        super().__init__(parent)
        self._value: float = 0.0
        self._origin: float = 270.0  # 270 deg puts 0 deg at North (top)
        self._counter_clockwise: bool = True
        self._read_only: bool = True
        self._label: str = label
        self._accent = QtGui.QColor(accent_color)
        self.setMinimumSize(140, 140)
        self.setSizePolicy(
            QtWidgets.QSizePolicy.Policy.Expanding,
            QtWidgets.QSizePolicy.Policy.Expanding,
        )

    def value(self) -> float:
        return self._value

    def setValue(self, deg: float) -> None:
        val = float(deg) % 360.0
        if abs(val - self._value) > 1e-4:
            self._value = val
            self.valueChanged.emit(self._value)
            self.update()

    def origin(self) -> float:
        return self._origin

    def setOrigin(self, deg: float) -> None:
        self._origin = float(deg) % 360.0
        self.update()

    def setLabel(self, label: str) -> None:
        self._label = label
        self.update()

    def setAccentColor(self, color: str | QtGui.QColor) -> None:
        self._accent = QtGui.QColor(color)
        self.update()

    # Legacy QwtDial compatibility methods
    def setReadOnly(self, ro: bool) -> None:
        self._read_only = bool(ro)

    def setLineWidth(self, _w: int) -> None:
        pass

    def setFrameShadow(self, _s: object) -> None:
        pass

    def setDirection(self, _d: object) -> None:
        pass

    def setNeedle(self, _n: object) -> None:
        pass

    def _to_screen_angle(self, angle_deg: float) -> float:
        """Convert dial angle to QPainter screen angle (0=East, +clockwise)."""
        if self._counter_clockwise:
            return (self._origin - angle_deg) % 360.0
        return (self._origin + angle_deg) % 360.0

    def paintEvent(self, _event: QtGui.QPaintEvent) -> None:
        painter = QtGui.QPainter(self)
        painter.setRenderHint(QtGui.QPainter.RenderHint.Antialiasing, True)
        painter.setRenderHint(QtGui.QPainter.RenderHint.TextAntialiasing, True)

        w = float(self.width())
        h = float(self.height())
        footer_h = 24.0
        dial_size = min(w - 12.0, h - footer_h - 8.0)
        if dial_size < 40.0:
            return

        cx = w / 2.0
        cy = (h - footer_h) / 2.0
        center = QtCore.QPointF(cx, cy)
        radius = dial_size / 2.0

        # Outer bezel & dark dial face
        grad = QtGui.QRadialGradient(center, radius)
        grad.setColorAt(0.0, QtGui.QColor("#1e293b"))
        grad.setColorAt(0.85, QtGui.QColor("#0f172a"))
        grad.setColorAt(1.0, QtGui.QColor("#0b1120"))
        painter.setPen(QtGui.QPen(QtGui.QColor("#334155"), 2.0))
        painter.setBrush(QtGui.QBrush(grad))
        painter.drawEllipse(center, radius, radius)

        # Degree ticks
        for deg in range(0, 360, 10):
            scr = math.radians(self._to_screen_angle(deg))
            is_cardinal = deg % 90 == 0
            is_major = deg % 30 == 0
            inner_r = radius - (11.0 if is_cardinal else (8.0 if is_major else 4.5))
            outer_r = radius - 2.5
            pen_w = 2.0 if is_cardinal else (1.3 if is_major else 0.8)
            col = QtGui.QColor("#e2e8f0") if is_major else QtGui.QColor("#64748b")
            painter.setPen(QtGui.QPen(col, pen_w))
            painter.drawLine(
                QtCore.QPointF(cx + math.cos(scr) * inner_r, cy + math.sin(scr) * inner_r),
                QtCore.QPointF(cx + math.cos(scr) * outer_r, cy + math.sin(scr) * outer_r),
            )

        # Cardinal N/E/S/W labels
        font = painter.font()
        font.setPointSizeF(max(8.0, min(10.5, radius * 0.13)))
        font.setBold(True)
        painter.setFont(font)
        cardinals = [(0, "N", "#f87171"), (90, "W", "#cbd5e1"), (180, "S", "#cbd5e1"), (270, "E", "#cbd5e1")]
        label_r = radius - 21.0
        for deg, txt, hex_col in cardinals:
            scr = math.radians(self._to_screen_angle(deg))
            lx = cx + math.cos(scr) * label_r
            ly = cy + math.sin(scr) * label_r
            painter.setPen(QtGui.QColor(hex_col))
            rect = QtCore.QRectF(lx - 12.0, ly - 10.0, 24.0, 20.0)
            painter.drawText(rect, QtCore.Qt.AlignmentFlag.AlignCenter, txt)

        # Needle & hub
        scr_deg = self._to_screen_angle(self._value)
        _draw_needle(
            painter,
            center,
            scr_deg,
            tip_radius=radius - 14.0,
            tail_radius=radius * 0.24,
            half_width=max(4.0, radius * 0.085),
            color=self._accent,
            outline=QtGui.QColor("#f8fafc"),
        )
        painter.setPen(QtGui.QPen(QtGui.QColor("#0f172a"), 1.5))
        painter.setBrush(QtGui.QColor("#f8fafc"))
        painter.drawEllipse(center, 4.5, 4.5)

        # Crisp footer badge
        badge_font = painter.font()
        badge_font.setPointSizeF(9.5)
        badge_font.setBold(True)
        painter.setFont(badge_font)
        painter.setPen(self._accent)
        footer_rect = QtCore.QRectF(4.0, h - footer_h, w - 8.0, footer_h - 2.0)
        painter.drawText(
            footer_rect,
            QtCore.Qt.AlignmentFlag.AlignCenter,
            f"{self._label}: {self._value:05.1f}°",
        )


class _SubAngleProxy:
    """Compatibility proxy so legacy ``ui.compassServo.setValue(...)`` calls work."""

    def __init__(self, parent: "ConcentricArenaCompass", channel: str) -> None:
        self._parent = parent
        self._channel = channel
        self._origin = 270.0

    def value(self) -> float:
        return self._parent.get_channel(self._channel)

    def setValue(self, val: float) -> None:
        self._parent.set_channel(self._channel, val)

    def setOrigin(self, deg: float) -> None:
        self._origin = float(deg) % 360.0

    def setNeedle(self, _needle: object) -> None:
        pass


class ConcentricArenaCompass(QtWidgets.QWidget):
    """Concentric 3-ring multimodal arena compass (Servo/Wind, Heading, Slip).

    Replaces the legacy overlapping 3-widget QwtCompass stack on the Live tab
    with a single anti-aliased concentric scientific instrument + numeric legend.
    """

    anglesChanged = Signal(float, float, float)

    def __init__(self, parent: QtWidgets.QWidget | None = None) -> None:
        super().__init__(parent)
        self._servo: float = 90.0
        self._heading: float = 0.0
        self._slip: float = 0.0
        self._origin: float = 270.0

        self.servo_proxy = _SubAngleProxy(self, "servo")
        self.heading_proxy = _SubAngleProxy(self, "heading")
        self.slip_proxy = _SubAngleProxy(self, "slip")

        self.setMinimumSize(250, 270)
        self.setSizePolicy(
            QtWidgets.QSizePolicy.Policy.Expanding,
            QtWidgets.QSizePolicy.Policy.Expanding,
        )

    @property
    def servoAngle(self) -> float:
        return self._servo

    @property
    def headingAngle(self) -> float:
        return self._heading

    @property
    def slipAngle(self) -> float:
        return self._slip

    def get_channel(self, channel: str) -> float:
        if channel == "servo":
            return self._servo
        if channel == "heading":
            return self._heading
        return self._slip

    def set_channel(self, channel: str, deg: float) -> None:
        val = float(deg) % 360.0
        if channel == "servo":
            self._servo = val
        elif channel == "heading":
            self._heading = val
        elif channel == "slip":
            self._slip = val
        self.anglesChanged.emit(self._servo, self._heading, self._slip)
        self.update()

    def setAngles(self, servo_deg: float, heading_deg: float, slip_deg: float) -> None:
        self._servo = float(servo_deg) % 360.0
        self._heading = float(heading_deg) % 360.0
        self._slip = float(slip_deg) % 360.0
        self.anglesChanged.emit(self._servo, self._heading, self._slip)
        self.update()

    def angles(self) -> Tuple[float, float, float]:
        return (self._servo, self._heading, self._slip)

    def _to_screen_angle(self, angle_deg: float) -> float:
        # Counter-clockwise convention with North (0 deg) at 270 screen deg (top)
        return (self._origin - angle_deg) % 360.0

    def paintEvent(self, _event: QtGui.QPaintEvent) -> None:
        painter = QtGui.QPainter(self)
        painter.setRenderHint(QtGui.QPainter.RenderHint.Antialiasing, True)
        painter.setRenderHint(QtGui.QPainter.RenderHint.TextAntialiasing, True)

        w = float(self.width())
        h = float(self.height())
        legend_h = 46.0
        avail_h = max(80.0, h - legend_h - 6.0)
        dial_d = min(w - 12.0, avail_h)
        r_outer = dial_d / 2.0
        if r_outer < 45.0:
            return

        cx = w / 2.0
        cy = 4.0 + avail_h / 2.0
        center = QtCore.QPointF(cx, cy)

        r_mid = r_outer * 0.68
        r_inner = r_outer * 0.42

        servo_col = QtGui.QColor("#38bdf8")    # Sky cyan (Wind / Servo)
        heading_col = QtGui.QColor("#f59e0b")  # Amber gold (Fly Heading)
        slip_col = QtGui.QColor("#34d399")     # Emerald (Ground Slip)

        # Outer ring (Wind / Servo)
        grad_outer = QtGui.QRadialGradient(center, r_outer)
        grad_outer.setColorAt(0.0, QtGui.QColor("#1e293b"))
        grad_outer.setColorAt(1.0, QtGui.QColor("#0f172a"))
        painter.setPen(QtGui.QPen(servo_col.darker(135), 2.0))
        painter.setBrush(QtGui.QBrush(grad_outer))
        painter.drawEllipse(center, r_outer, r_outer)

        # Outer degree ticks + cardinals
        for deg in range(0, 360, 10):
            scr = math.radians(self._to_screen_angle(deg))
            is_cardinal = deg % 90 == 0
            is_major = deg % 30 == 0
            t_in = r_outer - (11.0 if is_cardinal else (7.5 if is_major else 4.0))
            t_out = r_outer - 2.0
            col = QtGui.QColor("#f1f5f9") if is_major else QtGui.QColor("#475569")
            painter.setPen(QtGui.QPen(col, 1.8 if is_cardinal else 1.0))
            painter.drawLine(
                QtCore.QPointF(cx + math.cos(scr) * t_in, cy + math.sin(scr) * t_in),
                QtCore.QPointF(cx + math.cos(scr) * t_out, cy + math.sin(scr) * t_out),
            )

        font = painter.font()
        font.setPointSizeF(max(8.5, min(10.5, r_outer * 0.10)))
        font.setBold(True)
        painter.setFont(font)
        card_r = r_outer - 20.0
        for deg, label, col_hex in [
            (0, "N", "#f87171"),
            (90, "W", "#cbd5e1"),
            (180, "S", "#cbd5e1"),
            (270, "E", "#cbd5e1"),
        ]:
            scr = math.radians(self._to_screen_angle(deg))
            lx = cx + math.cos(scr) * card_r
            ly = cy + math.sin(scr) * card_r
            painter.setPen(QtGui.QColor(col_hex))
            painter.drawText(
                QtCore.QRectF(lx - 11.0, ly - 10.0, 22.0, 20.0),
                QtCore.Qt.AlignmentFlag.AlignCenter,
                label,
            )

        # Outer Servo/Wind needle (drawn before inner rings so tip rides cleanly in outer annulus)
        _draw_needle(
            painter,
            center,
            self._to_screen_angle(self._servo),
            tip_radius=r_outer - 12.0,
            tail_radius=r_outer * 0.15,
            half_width=max(5.5, r_outer * 0.075),
            color=servo_col,
            outline=QtGui.QColor("#e0f2fe"),
        )

        # Middle ring (Fly Heading)
        painter.setPen(QtGui.QPen(heading_col.darker(130), 1.6))
        painter.setBrush(QtGui.QColor("#131c2e"))
        painter.drawEllipse(center, r_mid, r_mid)

        for deg in range(0, 360, 30):
            scr = math.radians(self._to_screen_angle(deg))
            painter.setPen(QtGui.QPen(QtGui.QColor("#64748b"), 1.0))
            painter.drawLine(
                QtCore.QPointF(cx + math.cos(scr) * (r_mid - 6.0), cy + math.sin(scr) * (r_mid - 6.0)),
                QtCore.QPointF(cx + math.cos(scr) * (r_mid - 1.5), cy + math.sin(scr) * (r_mid - 1.5)),
            )

        _draw_needle(
            painter,
            center,
            self._to_screen_angle(self._heading),
            tip_radius=r_mid - 7.0,
            tail_radius=r_mid * 0.18,
            half_width=max(4.5, r_mid * 0.09),
            color=heading_col,
            outline=QtGui.QColor("#fef3c7"),
        )

        # Inner ring (Ground Slip)
        painter.setPen(QtGui.QPen(slip_col.darker(130), 1.5))
        painter.setBrush(QtGui.QColor("#0b1120"))
        painter.drawEllipse(center, r_inner, r_inner)

        _draw_needle(
            painter,
            center,
            self._to_screen_angle(self._slip),
            tip_radius=r_inner - 5.0,
            tail_radius=r_inner * 0.22,
            half_width=max(3.5, r_inner * 0.12),
            color=slip_col,
            outline=QtGui.QColor("#d1fae5"),
        )

        # Center pivot cap
        painter.setPen(QtGui.QPen(QtGui.QColor("#0f172a"), 1.5))
        painter.setBrush(QtGui.QColor("#f8fafc"))
        painter.drawEllipse(center, 4.5, 4.5)

        # Clean 3-column readout legend bar at bottom (zero overlap)
        legend_top = h - legend_h
        card_rect = QtCore.QRectF(4.0, legend_top, w - 8.0, legend_h - 4.0)
        painter.setPen(QtGui.QPen(QtGui.QColor("#334155"), 1.0))
        painter.setBrush(QtGui.QColor("#0f172a"))
        painter.drawRoundedRect(card_rect, 6.0, 6.0)

        col_w = card_rect.width() / 3.0
        items = [
            ("SERVO / WIND", f"{(self._servo - 90.0) % 360.0:05.1f}°", servo_col),
            ("HEADING", f"{self._heading % 360.0:05.1f}°", heading_col),
            ("SLIP", f"{self._slip % 360.0:05.1f}°", slip_col),
        ]
        lbl_font = QtGui.QFont(painter.font())
        lbl_font.setPointSizeF(7.5)
        lbl_font.setBold(True)
        val_font = QtGui.QFont(painter.font())
        val_font.setPointSizeF(10.0)
        val_font.setBold(True)

        for idx, (title, val_str, col) in enumerate(items):
            x0 = card_rect.left() + idx * col_w
            painter.setFont(lbl_font)
            painter.setPen(col.lighter(115))
            painter.drawText(
                QtCore.QRectF(x0, legend_top + 3.0, col_w, 15.0),
                QtCore.Qt.AlignmentFlag.AlignCenter,
                title,
            )
            painter.setFont(val_font)
            painter.setPen(QtGui.QColor("#f8fafc"))
            painter.drawText(
                QtCore.QRectF(x0, legend_top + 18.0, col_w, 20.0),
                QtCore.Qt.AlignmentFlag.AlignCenter,
                val_str,
            )


class LedIndicator(QtWidgets.QWidget):
    """Glowing status pill indicator replacing KDE4 ``KLed``.

    Displays active odor state across BOTH Valve 1 and Valve 2 (fixing the legacy
    bug where ``useValve2=True`` left the LED permanently dark) along with live
    individual valve states and packet frequency.
    """

    stateChanged = Signal(bool)

    def __init__(
        self,
        parent: QtWidgets.QWidget | None = None,
        label: str = "ODOR DELIVERY",
    ) -> None:
        super().__init__(parent)
        self._is_on: bool = False
        self._v1: bool = False
        self._v2: bool = False
        self._v3: bool = False
        self._freq_hz: float = 0.0
        self._label: str = label
        self.setMinimumHeight(26)
        self.setSizePolicy(
            QtWidgets.QSizePolicy.Policy.Expanding,
            QtWidgets.QSizePolicy.Policy.Fixed,
        )
        self._sync_tooltip()

    def isOn(self) -> bool:
        return self._is_on

    def on(self) -> None:
        self.setState(True, valve1=self._v1 or True, valve2=self._v2, valve3=self._v3, freq_hz=self._freq_hz)

    def off(self) -> None:
        self.setState(False, valve1=False, valve2=False, valve3=False, freq_hz=self._freq_hz)

    def setState(
        self,
        active: bool,
        *,
        valve1: bool | None = None,
        valve2: bool | None = None,
        valve3: bool | None = None,
        freq_hz: float | None = None,
    ) -> None:
        new_state = bool(active)
        if valve1 is not None:
            self._v1 = bool(valve1)
        if valve2 is not None:
            self._v2 = bool(valve2)
        if valve3 is not None:
            self._v3 = bool(valve3)
        if freq_hz is not None:
            self._freq_hz = float(freq_hz)

        changed = new_state != self._is_on
        self._is_on = new_state
        self._sync_tooltip()
        if changed:
            self.stateChanged.emit(self._is_on)
        self.update()

    # Legacy KLed compatibility methods
    def setShape(self, _shape: object) -> None:
        pass

    def setDarkFactor(self, _factor: int) -> None:
        pass

    def _sync_tooltip(self) -> None:
        self.setToolTip(
            f"{self._label}: {'ACTIVE' if self._is_on else 'OFF'}\n"
            f"Valve 1: {'ON' if self._v1 else 'OFF'} | "
            f"Valve 2: {'ON' if self._v2 else 'OFF'} | "
            f"Valve 3: {'ON' if self._v3 else 'OFF'}\n"
            f"Packet Frequency: {self._freq_hz:.2f} Hz"
        )

    def paintEvent(self, _event: QtGui.QPaintEvent) -> None:
        painter = QtGui.QPainter(self)
        painter.setRenderHint(QtGui.QPainter.RenderHint.Antialiasing, True)
        painter.setRenderHint(QtGui.QPainter.RenderHint.TextAntialiasing, True)

        rect = QtCore.QRectF(1.5, 1.5, max(10.0, self.width() - 3.0), max(10.0, self.height() - 3.0))
        radius = min(8.0, rect.height() / 2.0)

        if self._is_on:
            bg = QtGui.QLinearGradient(rect.topLeft(), rect.bottomLeft())
            bg.setColorAt(0.0, QtGui.QColor("#16a34a"))
            bg.setColorAt(1.0, QtGui.QColor("#15803d"))
            border = QtGui.QColor("#4ade80")
            dot_col = QtGui.QColor("#bbf7d0")
            txt_col = QtGui.QColor("#f0fdf4")
        else:
            bg = QtGui.QLinearGradient(rect.topLeft(), rect.bottomLeft())
            bg.setColorAt(0.0, QtGui.QColor("#1e293b"))
            bg.setColorAt(1.0, QtGui.QColor("#0f172a"))
            border = QtGui.QColor("#334155")
            dot_col = QtGui.QColor("#475569")
            txt_col = QtGui.QColor("#94a3b8")

        painter.setPen(QtGui.QPen(border, 1.4))
        painter.setBrush(QtGui.QBrush(bg))
        painter.drawRoundedRect(rect, radius, radius)

        # Glowing left status dot
        dot_r = min(5.0, rect.height() * 0.25)
        dot_center = QtCore.QPointF(rect.left() + 14.0, rect.center().y())
        painter.setPen(QtCore.Qt.PenStyle.NoPen)
        painter.setBrush(dot_col)
        painter.drawEllipse(dot_center, dot_r, dot_r)

        # Crisp status text
        if rect.height() >= 18.0:
            font = painter.font()
            font.setPointSizeF(8.5)
            font.setBold(True)
            painter.setFont(font)
            painter.setPen(txt_col)
            v1_s = "ON" if self._v1 else "off"
            v2_s = "ON" if self._v2 else "off"
            state_str = "ODOR PULSE ON" if self._is_on else "ODOR IDLE"
            detail = f"{state_str}   •   V1: {v1_s}  |  V2: {v2_s}  ({self._freq_hz:.1f} Hz)"
            text_rect = QtCore.QRectF(rect.left() + 26.0, rect.top(), rect.width() - 32.0, rect.height())
            painter.drawText(
                text_rect,
                QtCore.Qt.AlignmentFlag.AlignVCenter | QtCore.Qt.AlignmentFlag.AlignLeft,
                detail,
            )


class RangeSlider(QtWidgets.QWidget):
    """Dual-handle horizontal trajectory slice slider (`[low% .. high%]`).

    Replaces the unmaintained PyQt4 ``qrangeslider`` package and docks cleanly
    under the 2x2 quadrant trajectory plot to slice rendered trajectory history.
    """

    rangeChanged = Signal(int, int)

    def __init__(
        self,
        parent: QtWidgets.QWidget | None = None,
        minimum: int = 0,
        maximum: int = 100,
    ) -> None:
        super().__init__(parent)
        self._min: int = int(minimum)
        self._max: int = max(int(maximum), self._min + 1)
        self._low: int = self._min
        self._high: int = self._max
        self._dragging: str | None = None
        self._drag_offset: int = 0

        self.setMinimumHeight(28)
        self.setMaximumHeight(34)
        self.setSizePolicy(
            QtWidgets.QSizePolicy.Policy.Expanding,
            QtWidgets.QSizePolicy.Policy.Fixed,
        )
        self.setToolTip("Drag handles to slice displayed trajectory history [start% .. end%]")

    def minimum(self) -> int:
        return self._min

    def maximum(self) -> int:
        return self._max

    def low(self) -> int:
        return self._low

    def high(self) -> int:
        return self._high

    def values(self) -> Tuple[int, int]:
        return (self._low, self._high)

    def setRange(self, minimum: int, maximum: int) -> None:
        self._min = int(minimum)
        self._max = max(int(maximum), self._min + 1)
        self._low = max(self._min, min(self._low, self._max))
        self._high = max(self._low, min(self._high, self._max))
        self.update()

    def setValues(self, low: int, high: int) -> None:
        new_low = max(self._min, min(int(low), self._max))
        new_high = max(new_low, min(int(high), self._max))
        if (new_low, new_high) != (self._low, self._high):
            self._low = new_low
            self._high = new_high
            self.rangeChanged.emit(self._low, self._high)
            self.update()

    # Legacy QRangeSlider compatibility no-ops
    def setBackgroundStyle(self, _css: str) -> None:
        pass

    def setSpanStyle(self, _css: str) -> None:
        pass

    def _track_geometry(self) -> Tuple[float, float]:
        label_w = 138.0
        left = label_w + 10.0
        right = max(left + 40.0, float(self.width()) - 12.0)
        return left, right

    def _val_to_x(self, val: int) -> float:
        left, right = self._track_geometry()
        frac = (val - self._min) / float(self._max - self._min)
        return left + frac * (right - left)

    def _x_to_val(self, x: float) -> int:
        left, right = self._track_geometry()
        frac = max(0.0, min(1.0, (x - left) / max(1.0, right - left)))
        return int(round(self._min + frac * (self._max - self._min)))

    def mousePressEvent(self, event: QtGui.QMouseEvent) -> None:
        pos_x = float(event.position().x()) if hasattr(event, "position") else float(event.x())
        x_low = self._val_to_x(self._low)
        x_high = self._val_to_x(self._high)
        if abs(pos_x - x_low) <= 10.0:
            self._dragging = "low"
        elif abs(pos_x - x_high) <= 10.0:
            self._dragging = "high"
        elif x_low < pos_x < x_high:
            self._dragging = "span"
            self._drag_offset = self._x_to_val(pos_x) - self._low
        else:
            clicked = self._x_to_val(pos_x)
            if abs(clicked - self._low) < abs(clicked - self._high):
                self.setValues(clicked, self._high)
                self._dragging = "low"
            else:
                self.setValues(self._low, clicked)
                self._dragging = "high"

    def mouseMoveEvent(self, event: QtGui.QMouseEvent) -> None:
        if not self._dragging:
            return
        pos_x = float(event.position().x()) if hasattr(event, "position") else float(event.x())
        val = self._x_to_val(pos_x)
        if self._dragging == "low":
            self.setValues(min(val, self._high), self._high)
        elif self._dragging == "high":
            self.setValues(self._low, max(val, self._low))
        elif self._dragging == "span":
            span = self._high - self._low
            new_low = max(self._min, min(val - self._drag_offset, self._max - span))
            self.setValues(new_low, new_low + span)

    def mouseReleaseEvent(self, _event: QtGui.QMouseEvent) -> None:
        self._dragging = None

    def paintEvent(self, _event: QtGui.QPaintEvent) -> None:
        painter = QtGui.QPainter(self)
        painter.setRenderHint(QtGui.QPainter.RenderHint.Antialiasing, True)
        painter.setRenderHint(QtGui.QPainter.RenderHint.TextAntialiasing, True)

        h = float(self.height())
        cy = h / 2.0
        left, right = self._track_geometry()

        # Left label
        font = painter.font()
        font.setPointSizeF(8.5)
        font.setBold(True)
        painter.setFont(font)
        painter.setPen(QtGui.QColor("#cbd5e1"))
        painter.drawText(
            QtCore.QRectF(4.0, 0.0, left - 12.0, h),
            QtCore.Qt.AlignmentFlag.AlignVCenter | QtCore.Qt.AlignmentFlag.AlignLeft,
            f"Tail Slice: {self._low}%–{self._high}%",
        )

        # Base track
        track_rect = QtCore.QRectF(left, cy - 3.0, right - left, 6.0)
        painter.setPen(QtCore.Qt.PenStyle.NoPen)
        painter.setBrush(QtGui.QColor("#1e293b"))
        painter.drawRoundedRect(track_rect, 3.0, 3.0)

        # Active span
        x_low = self._val_to_x(self._low)
        x_high = self._val_to_x(self._high)
        span_rect = QtCore.QRectF(x_low, cy - 3.0, max(2.0, x_high - x_low), 6.0)
        painter.setBrush(QtGui.QColor("#38bdf8"))
        painter.drawRoundedRect(span_rect, 3.0, 3.0)

        # Handles
        for hx in (x_low, x_high):
            painter.setPen(QtGui.QPen(QtGui.QColor("#0f172a"), 1.5))
            painter.setBrush(QtGui.QColor("#f8fafc"))
            painter.drawEllipse(QtCore.QPointF(hx, cy), 7.0, 7.0)


__all__ = [
    "CompassWidget",
    "ConcentricArenaCompass",
    "LedIndicator",
    "RangeSlider",
]
