"""Small Qt painters. Frame data is sampled independently of painting."""
import math

from PyQt5.QtCore import Qt, QPointF, QRectF
from PyQt5.QtGui import QColor, QPainter, QPainterPath, QPen, QFont
from PyQt5.QtWidgets import QWidget

from telemetry import number


def pen(color, width=1, style=Qt.SolidLine):
    return QPen(QColor(color), width, style, Qt.RoundCap, Qt.RoundJoin)


def font(p, pixels, bold=False):
    f = QFont(p.font())
    f.setPixelSize(pixels)
    f.setBold(bold)
    p.setFont(f)


class Trend(QWidget):
    def __init__(self, title, unit, series, parent=None):
        super().__init__(parent)
        self.title, self.unit, self.series = title, unit, series
        self.rows = []
        self.last_values = None
        self.last_change = float("-inf")
        self.setMinimumSize(270, 99)

    def set_rows(self, rows):
        if rows:
            latest = rows[-1]
            values = tuple(latest.get(k) for k, _, _ in self.series)
            end = latest["t_s"]
            if values != self.last_values or not self.rows or end <= self.rows[-1]["t_s"] or end - self.rows[-1]["t_s"] > .3:
                self.last_change = end
            self.last_values = values
            self.rows = rows
            if end - self.last_change > 12.3:
                return  # Fully constant viewport. A change or a seek repaints immediately.
        else:
            self.rows = []
        self.update()

    def paintEvent(self, event):
        p = QPainter(self)
        p.fillRect(self.rect(), QColor("white"))
        p.setRenderHint(QPainter.Antialiasing)
        w, h = self.width(), self.height()
        p.setPen(QColor("#1c3450"))
        font(p, 13, True)
        title = self.title + ("  /  " + self.unit if self.unit else "")
        p.drawText(12, 20, title)
        x = 26 + p.fontMetrics().horizontalAdvance(title)
        font(p, 11)
        y = 19
        for _, label, color in self.series:
            width = p.fontMetrics().horizontalAdvance(label)
            if x + width + 22 > w:
                x, y = 14, y + 16
            p.setPen(pen(color, 2.8))
            p.drawLine(x, y - 4, x + 11, y - 4)
            p.setPen(QColor("#3b526c"))
            p.drawText(x + 16, y, label)
            x += width + 28
        box = QRectF(61, y + 12, w - 77, max(16, h - y - 35))
        end = self.rows[-1]["t_s"] if self.rows else 0
        rows = [r for r in self.rows if end - 12 <= r["t_s"] <= end]
        visible = [(k, color, [(r["t_s"], r.get(k)) for r in rows]) for k, _, color in self.series]
        values = [v for _, _, series in visible for t, v in series if number(v)]
        lo, hi = (min(values), max(values)) if values else (-1, 1)
        margin = max(.0001 if self.unit == "" else .1, (hi - lo) * .1)
        lo, hi = lo - margin, hi + margin
        for i in range(3):
            y = box.top() + i * box.height() / 2
            p.setPen(pen("#e6edf5"))
            p.drawLine(QPointF(box.left(), y), QPointF(box.right(), y))
            p.setPen(QColor("#657d95"))
            dec = 4 if hi - lo < .02 else 2
            if values:
                p.drawText(QRectF(0, y-8, 55, 16), Qt.AlignRight | Qt.AlignVCenter,
                           f"{hi - i * (hi-lo)/2:.{dec}f}")
        for i in range(5):
            x = box.left() + i * box.width()/4
            p.setPen(pen("#e6edf5"))
            p.drawLine(QPointF(x, box.top()), QPointF(x, box.bottom()))
            p.setPen(QColor("#657d95"))
            p.drawText(QRectF(x-25, box.bottom()+3, 50, 16), Qt.AlignCenter, f"{i*3-12} s")
        if not values:
            p.setPen(QColor("#7790a8"))
            p.drawText(box, Qt.AlignCenter, "暂无有效样本")
            return
        for _, color, series in visible:
            if not series:
                continue
            path = QPainterPath()
            prev = None
            last = None
            p.setPen(pen(color, 1.9))
            # Keep missing values as discontinuities even for sparse packets.
            for t, v in series:
                if not number(v):
                    prev = None
                    continue
                point = QPointF(box.right() - (end-t)*box.width()/12,
                                box.bottom() - (v-lo)*box.height()/(hi-lo))
                if prev is None or t - prev > .3:
                    path.moveTo(point)
                    p.drawEllipse(point, 1, 1)
                else:
                    path.lineTo(point)
                prev, last = t, point
            p.drawPath(path)
            if last is not None and prev is not None:
                p.setBrush(QColor(color))
                p.drawEllipse(last, 2, 2)
                p.setBrush(Qt.NoBrush)


class PoseView(QWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.q = self.preview = self.drag = self.reference = None
        self.az, self.el = -.65, .45
        self.setMinimumSize(240, 155)
        self.setCursor(Qt.OpenHandCursor)

    def set_pose(self, q, preview, reference=None):
        if (self.q, self.preview, self.reference) != (q, preview, reference):
            self.q, self.preview, self.reference = q, preview, reference
            self.update()

    def mousePressEvent(self, event):
        self.drag = event.pos()
        self.setCursor(Qt.ClosedHandCursor)

    def mouseReleaseEvent(self, event):
        self.drag = None
        self.setCursor(Qt.OpenHandCursor)

    def mouseDoubleClickEvent(self, event):
        self.az, self.el = -.65, .45
        self.update()

    def mouseMoveEvent(self, event):
        if self.drag is not None:
            move = event.pos() - self.drag
            self.az -= move.x() / 100
            self.el = min(1.50, max(-1.50, self.el + move.y()/100))
            self.drag = event.pos()
            self.update()

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.fillRect(self.rect(), QColor("#f8fbff"))
        w, h = self.width(), self.height()
        r = max(35, min(w*.38, (h-45)*.39))
        origin = QPointF(w*.50, h*.52)
        ca, sa = math.cos(self.az), math.sin(self.az)
        ce, se = math.cos(self.el), math.sin(self.el)

        def project(a, b, c):
            return origin + QPointF(r*(b*ca-a*sa), r*((a*ca+b*sa)*se-c*ce))

        def arrow(v, color, label, width, style=Qt.SolidLine, scale=1.0):
            end = project(*(scale*i for i in v))
            p.setPen(pen(color, width, style))
            p.drawLine(origin, end)
            a = math.atan2((end-origin).y(), (end-origin).x())
            p.setPen(pen(color, width))
            for k in (-.4, .4):
                p.drawLine(end, end - QPointF(7*math.cos(a+k), 7*math.sin(a+k)))
            p.drawText(end + QPointF(4, -2), label)

        font(p, 12, True)
        p.setPen(QColor("#223d58"))
        p.drawText(10, 18, "三维姿态   /   拖动旋转 · 双击复位")
        p.setPen(pen("#dce6f1"))
        for i in range(-3, 4):
            p.drawLine(project(-.85, i/4, 0), project(.85, i/4, 0))
            p.drawLine(project(i/4, -.85, 0), project(i/4, .85, 0))
        for i, label in enumerate("XYZ"):
            arrow([int(i == j) for j in range(3)], "#8298ac", label, 1.5, Qt.DashLine)
        if self.q:
            u, x, y, z = self.q
            axes = [(1-2*(y*y+z*z), 2*(x*y+u*z), 2*(x*z-u*y)),
                    (2*(x*y-u*z), 1-2*(x*x+z*z), 2*(y*z+u*x)),
                    (2*(x*z+u*y), 2*(y*z-u*x), 1-2*(x*x+y*y))]
            for v, color, label in zip(axes, ("#cf4841", "#008967", "#2b6ed5"), "XYZ"):
                arrow(v, color, label+"b", 2.4, scale=.77)
        if self.reference and self.preview != self.reference:
            yaw, pitch = map(math.radians, self.reference)
            arrow((math.cos(yaw)*math.cos(pitch), math.sin(yaw)*math.cos(pitch),
                   -math.sin(pitch)), "#2159cc", "", 2, Qt.DashLine, scale=1.12)
        if self.preview:
            yaw, pitch = map(math.radians, self.preview)
            arrow((math.cos(yaw)*math.cos(pitch), math.sin(yaw)*math.cos(pitch),
                   -math.sin(pitch)), "#ef8409", "预览", 3.4, scale=1.12)
        font(p, 11)
        p.setPen(QColor("#587188"))
        p.drawText(QRectF(2, h-22, w-4, 20), Qt.AlignCenter,
                   "灰轴参考   ·   蓝线原配置   ·   橙线预览   ·   " + ("彩色机体轴" if self.q else "未收到有效四元数"))
