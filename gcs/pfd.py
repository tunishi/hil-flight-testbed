"""
Uçak ekranı (PFD, primary flight display): yapay ufuk, yatış ölçeği, hız ve
irtifa şeritleri, heading şeridi. Hedefler (otopilotun tuttuğu değerler)
şeritlerde macenta işaretle gösterilir, gerçek kokpit ekranlarındaki gibi.

Yer istasyonunda iki tane yan yana durur: biri kartın kestirimini (otopilotun
"gördüğü" dünya), öteki FlightGear'ın gerçek durumunu gösterir. Arıza
enjeksiyonunda ikisinin ayrışması doğrudan görünür.

Birimler: hız m/s, irtifa m (basınç irtifası), açılar derece.
"""
import math

from PyQt6 import QtCore, QtGui, QtWidgets

SKY = QtGui.QColor("#3a6ea5")
GROUND = QtGui.QColor("#7b5534")
BG = QtGui.QColor("#15191e")
TAPE = QtGui.QColor(20, 24, 30, 200)
WHITE = QtGui.QColor("#f2f2f0")
DIM = QtGui.QColor("#9aa3ad")
AIRCRAFT = QtGui.QColor("#f2b134")
BUG = QtGui.QColor("#e05ad8")
WARN = QtGui.QColor("#f2b134")
ALERT = QtGui.QColor("#e5484d")

PX_PER_DEG = 4.2          # yunuslama ölçeği (ufuk alanının yüksekliğine göre yeniden ölçeklenir)


class PFD(QtWidgets.QWidget):
    def __init__(self, title, parent=None):
        super().__init__(parent)
        self.title = title
        self.s = None             # dict: roll pitch hdg ias alt (+ tgt_alt tgt_hdg tgt_spd), None = veri yok
        self.flag = None          # (metin, renk) — ekranın ortasında uyarı
        self.note = ""            # alt köşede küçük not (ör. arıza)
        self.setMinimumSize(280, 230)
        self.setSizePolicy(QtWidgets.QSizePolicy.Policy.Expanding, QtWidgets.QSizePolicy.Policy.Expanding)

    def set_state(self, s, flag=None, note=""):
        self.s, self.flag, self.note = s, flag, note
        self.update()

    # --- çizim ---
    def paintEvent(self, _ev):
        p = QtGui.QPainter(self)
        p.setRenderHint(QtGui.QPainter.RenderHint.Antialiasing)
        r = QtCore.QRectF(self.rect())
        path = QtGui.QPainterPath()
        path.addRoundedRect(r, 8, 8)
        p.fillPath(path, BG)
        p.setClipPath(path)

        tape_w = max(46.0, r.width() * 0.15)
        head_h = 22.0
        hdg_h = max(30.0, r.height() * 0.13)
        att = QtCore.QRectF(r.left() + tape_w, r.top() + head_h, r.width() - 2 * tape_w, r.height() - head_h - hdg_h)

        s = self.s
        self._title(p, QtCore.QRectF(r.left(), r.top(), r.width(), head_h))
        if s is None:
            p.fillRect(att, QtGui.QColor("#22272e"))
            self._center_text(p, att, "VERİ YOK", DIM, 14)
            return
        self._attitude(p, att, s["roll"], s["pitch"])
        self._speed(p, QtCore.QRectF(r.left(), att.top(), tape_w, att.height()), s["ias"], s.get("tgt_spd"))
        self._altitude(p, QtCore.QRectF(att.right(), att.top(), tape_w, att.height()), s["alt"], s.get("tgt_alt"))
        self._heading(p, QtCore.QRectF(r.left(), att.bottom(), r.width(), hdg_h), s["hdg"], s.get("tgt_hdg"))
        if self.flag:
            text, color = self.flag
            self._center_text(p, att.adjusted(0, att.height() * 0.45, 0, 0), text, color, 13, box=True)
        if self.note:
            p.setPen(WARN)
            p.setFont(self._font(8, True))
            p.drawText(att.adjusted(6, 0, -6, -4), QtCore.Qt.AlignmentFlag.AlignBottom |
                       QtCore.Qt.AlignmentFlag.AlignLeft, self.note)

    def _font(self, pt, bold=False, mono=False):
        f = QtGui.QFont("Consolas" if mono else "Segoe UI")
        f.setPointSizeF(pt)
        f.setBold(bold)
        return f

    def _title(self, p, rect):
        p.setPen(DIM)
        p.setFont(self._font(8.5, True))
        p.drawText(rect.adjusted(10, 0, -10, 0), QtCore.Qt.AlignmentFlag.AlignVCenter, self.title.upper())

    def _center_text(self, p, rect, text, color, pt, box=False):
        p.setFont(self._font(pt, True))
        if box:
            fm = QtGui.QFontMetricsF(p.font())
            w, h = fm.horizontalAdvance(text) + 18, fm.height() + 8
            br = QtCore.QRectF(rect.center().x() - w / 2, rect.center().y() - h / 2, w, h)
            p.setPen(QtCore.Qt.PenStyle.NoPen)
            p.setBrush(QtGui.QColor(10, 12, 16, 215))
            p.drawRoundedRect(br, 4, 4)
            p.setPen(QtGui.QPen(color, 1.5))
            p.setBrush(QtCore.Qt.BrushStyle.NoBrush)
            p.drawRoundedRect(br, 4, 4)
            rect = br
        p.setPen(color)
        p.drawText(rect, QtCore.Qt.AlignmentFlag.AlignCenter, text)

    def _attitude(self, p, rect, roll, pitch):
        p.save()
        p.setClipRect(rect)
        c = rect.center()
        ppd = PX_PER_DEG * rect.height() / 230.0
        big = 3 * max(rect.width(), rect.height())
        p.translate(c)
        p.rotate(-roll)
        p.translate(0, pitch * ppd)
        p.fillRect(QtCore.QRectF(-big, -big, 2 * big, big), SKY)
        p.fillRect(QtCore.QRectF(-big, 0, 2 * big, big), GROUND)
        p.setPen(QtGui.QPen(WHITE, 1.6))
        p.drawLine(QtCore.QPointF(-big, 0), QtCore.QPointF(big, 0))
        # yunuslama merdiveni: yalnız ortadaki bölgede (yatış yayına binmesin)
        p.restore()
        p.save()
        inner = QtCore.QRectF(rect.left() + rect.width() * 0.18, rect.top() + rect.height() * 0.24,
                              rect.width() * 0.64, rect.height() * 0.62)
        p.setClipRect(inner)
        p.translate(c)
        p.rotate(-roll)
        p.translate(0, pitch * ppd)
        p.setFont(self._font(7.5, False, True))
        base = int(round(pitch / 5.0)) * 5
        for deg in range(base - 20, base + 25, 5):
            if deg == 0:
                continue
            y = -deg * ppd
            half = (rect.width() * 0.16) if deg % 10 == 0 else (rect.width() * 0.07)
            p.setPen(QtGui.QPen(WHITE, 1.2))
            p.drawLine(QtCore.QPointF(-half, y), QtCore.QPointF(half, y))
            if deg % 10 == 0:
                for sx, al in ((-1, QtCore.Qt.AlignmentFlag.AlignRight), (1, QtCore.Qt.AlignmentFlag.AlignLeft)):
                    tr = QtCore.QRectF(-half - 26, y - 8, 22, 16) if sx < 0 else QtCore.QRectF(half + 4, y - 8, 22, 16)
                    p.drawText(tr, al | QtCore.Qt.AlignmentFlag.AlignVCenter, f"{abs(deg)}")
        p.restore()

        # yatış ölçeği (sabit) ve gösterge (uçakla döner)
        p.save()
        p.setClipRect(rect)
        p.translate(c)
        rad = min(rect.width(), rect.height()) * 0.42
        p.setPen(QtGui.QPen(WHITE, 1.4))
        p.drawArc(QtCore.QRectF(-rad, -rad, 2 * rad, 2 * rad), (90 - 60) * 16, 120 * 16)
        for a in (-60, -45, -30, -20, -10, 0, 10, 20, 30, 45, 60):
            L = 10 if a in (-60, -30, 0, 30, 60) else 6
            th = math.radians(a)
            x0, y0 = rad * math.sin(th), -rad * math.cos(th)
            x1, y1 = (rad + L) * math.sin(th), -(rad + L) * math.cos(th)
            p.drawLine(QtCore.QPointF(x0, y0), QtCore.QPointF(x1, y1))
        p.rotate(-roll)
        tri = QtGui.QPolygonF([QtCore.QPointF(0, -rad + 1), QtCore.QPointF(-7, -rad + 13), QtCore.QPointF(7, -rad + 13)])
        p.setBrush(WHITE)
        p.setPen(QtCore.Qt.PenStyle.NoPen)
        p.drawPolygon(tri)
        p.restore()

        # sabit uçak sembolü
        p.save()
        p.translate(c)
        w = rect.width() * 0.17
        pen = QtGui.QPen(QtGui.QColor("#111"), 6, cap=QtCore.Qt.PenCapStyle.RoundCap)
        for col, width in ((QtGui.QColor("#111"), 6.0), (AIRCRAFT, 3.4)):
            pen = QtGui.QPen(col, width)
            pen.setCapStyle(QtCore.Qt.PenCapStyle.RoundCap)
            pen.setJoinStyle(QtCore.Qt.PenJoinStyle.RoundJoin)
            p.setPen(pen)
            p.drawPolyline(QtGui.QPolygonF([QtCore.QPointF(-w - 24, 0), QtCore.QPointF(-24, 0),
                                            QtCore.QPointF(-12, 9)]))
            p.drawPolyline(QtGui.QPolygonF([QtCore.QPointF(w + 24, 0), QtCore.QPointF(24, 0),
                                            QtCore.QPointF(12, 9)]))
            p.drawPoint(QtCore.QPointF(0, 0))
        p.restore()

        # yatış / yunuslama sayısal
        p.setPen(WHITE)
        p.setFont(self._font(8, False, True))
        p.drawText(rect.adjusted(6, 0, -6, -4), QtCore.Qt.AlignmentFlag.AlignRight |
                   QtCore.Qt.AlignmentFlag.AlignBottom, f"yatış {roll:+5.1f}°\npitch {pitch:+5.1f}°")

    def _tape(self, p, rect, value, step, label_every, scale_px, bug, left, unit, fmt):
        """Dikey şerit: value ortada; bug hedef işareti."""
        p.save()
        p.setClipRect(rect)
        p.fillRect(rect, TAPE)
        cy = rect.center().y() + 16
        p.setFont(self._font(8, False, True))
        span = rect.height() / 2 / scale_px
        first = math.floor((value - span) / step) * step
        v = first
        while v <= value + span + step:
            y = cy - (v - value) * scale_px
            major = abs(round(v / label_every) * label_every - v) < 1e-6
            L = 9 if major else 5
            p.setPen(QtGui.QPen(WHITE if major else DIM, 1))
            if left:
                p.drawLine(QtCore.QPointF(rect.right() - L, y), QtCore.QPointF(rect.right(), y))
                if major:
                    p.drawText(QtCore.QRectF(rect.left(), y - 8, rect.width() - 12, 16),
                               QtCore.Qt.AlignmentFlag.AlignRight | QtCore.Qt.AlignmentFlag.AlignVCenter, fmt(v))
            else:
                p.drawLine(QtCore.QPointF(rect.left(), y), QtCore.QPointF(rect.left() + L, y))
                if major:
                    p.drawText(QtCore.QRectF(rect.left() + 12, y - 8, rect.width() - 12, 16),
                               QtCore.Qt.AlignmentFlag.AlignLeft | QtCore.Qt.AlignmentFlag.AlignVCenter, fmt(v))
            v += step
        if bug is not None and math.isfinite(bug):
            y = min(max(cy - (bug - value) * scale_px, rect.top() + 6), rect.bottom() - 6)
            x = rect.right() if left else rect.left()
            d = -1 if left else 1
            poly = QtGui.QPolygonF([QtCore.QPointF(x, y - 7), QtCore.QPointF(x + d * 7, y - 7),
                                    QtCore.QPointF(x + d * 7, y + 7), QtCore.QPointF(x, y + 7),
                                    QtCore.QPointF(x + d * 4, y)])
            p.setPen(QtCore.Qt.PenStyle.NoPen)
            p.setBrush(BUG)
            p.drawPolygon(poly)
        p.fillRect(QtCore.QRectF(rect.left(), rect.top(), rect.width(), 32), QtGui.QColor(10, 12, 16, 235))
        # değer kutusu
        bh = 22
        box = QtCore.QRectF(rect.left() + 2, cy - bh / 2, rect.width() - 4, bh)
        p.setPen(QtGui.QPen(WHITE, 1.2))
        p.setBrush(QtGui.QColor("#05070a"))
        p.drawRoundedRect(box, 3, 3)
        p.setFont(self._font(9.5, True, True))
        p.drawText(box, QtCore.Qt.AlignmentFlag.AlignCenter, fmt(value, True))
        p.setPen(DIM)
        p.setFont(self._font(7.5))
        p.drawText(rect.adjusted(0, 2, 0, 0), QtCore.Qt.AlignmentFlag.AlignHCenter | QtCore.Qt.AlignmentFlag.AlignTop, unit)
        if bug is not None and math.isfinite(bug):
            p.setPen(BUG)
            p.setFont(self._font(8, True, True))
            p.drawText(rect.adjusted(0, 15, 0, 0), QtCore.Qt.AlignmentFlag.AlignHCenter |
                       QtCore.Qt.AlignmentFlag.AlignTop, fmt(bug, True))
        p.restore()

    def _speed(self, p, rect, ias, tgt):
        self._tape(p, rect, ias, 1.0, 5.0, rect.height() / 40.0, tgt, True, "m/s",
                   lambda v, cur=False: f"{v:.1f}" if cur else f"{v:.0f}")

    def _altitude(self, p, rect, alt, tgt):
        self._tape(p, rect, alt, 10.0, 50.0, rect.height() / 300.0, tgt, False, "m",
                   lambda v, cur=False: f"{v:.0f}")

    def _heading(self, p, rect, hdg, tgt):
        p.save()
        p.setClipRect(rect)
        p.fillRect(rect, TAPE)
        cx = rect.center().x()
        ppd = rect.width() / 80.0
        p.setFont(self._font(8, False, True))
        base = int(math.floor(hdg / 5.0)) * 5
        names = {0: "K", 90: "D", 180: "G", 270: "B"}
        for d in range(base - 45, base + 50, 5):
            x = cx + (d - hdg) * ppd
            major = d % 10 == 0
            p.setPen(QtGui.QPen(WHITE if major else DIM, 1))
            p.drawLine(QtCore.QPointF(x, rect.top()), QtCore.QPointF(x, rect.top() + (8 if major else 4)))
            if d % 10 == 0:
                dd = d % 360
                txt = names.get(dd, f"{dd // 10:02d}")
                p.drawText(QtCore.QRectF(x - 15, rect.top() + 8, 30, rect.height() - 8),
                           QtCore.Qt.AlignmentFlag.AlignHCenter | QtCore.Qt.AlignmentFlag.AlignVCenter, txt)
        if tgt is not None and math.isfinite(tgt):
            dx = ((tgt - hdg + 180) % 360) - 180
            x = min(max(cx + dx * ppd, rect.left() + 6), rect.right() - 6)
            poly = QtGui.QPolygonF([QtCore.QPointF(x - 7, rect.top()), QtCore.QPointF(x + 7, rect.top()),
                                    QtCore.QPointF(x + 7, rect.top() + 7), QtCore.QPointF(x, rect.top() + 4),
                                    QtCore.QPointF(x - 7, rect.top() + 7)])
            p.setPen(QtCore.Qt.PenStyle.NoPen)
            p.setBrush(BUG)
            p.drawPolygon(poly)
        box = QtCore.QRectF(cx - 26, rect.top() + 3, 52, rect.height() - 6)
        p.setPen(QtGui.QPen(WHITE, 1.2))
        p.setBrush(QtGui.QColor("#05070a"))
        p.drawRoundedRect(box, 3, 3)
        p.setFont(self._font(9.5, True, True))
        p.drawText(box, QtCore.Qt.AlignmentFlag.AlignCenter, f"{hdg % 360:03.0f}°")
        if tgt is not None and math.isfinite(tgt):
            p.fillRect(QtCore.QRectF(rect.left(), rect.top(), 66, rect.height()), QtGui.QColor(10, 12, 16, 235))
            p.setPen(BUG)
            p.setFont(self._font(7.5, True, True))
            p.drawText(rect.adjusted(6, 0, 0, 0),QtCore.Qt.AlignmentFlag.AlignLeft |
                       QtCore.Qt.AlignmentFlag.AlignVCenter, f"HDG {tgt % 360:03.0f}°")
        p.restore()
