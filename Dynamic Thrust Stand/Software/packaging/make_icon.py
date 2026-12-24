"""Render the app icon (packaging/pushpak.png, 256 px) from the sidebar logo."""
import sys
from pathlib import Path

from PyQt6.QtCore import QRectF, Qt
from PyQt6.QtGui import QColor, QGuiApplication, QImage, QPainter, QPainterPath
from PyQt6.QtSvg import QSvgRenderer

OUT = Path(__file__).resolve().parent / 'pushpak.png'
SVG = ('<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 30 30">'
       '<path d="M15 7v16M8 12h14M10 12l5-5 5 5" fill="none" stroke="#5AA6FF" stroke-width="2.4" '
       'stroke-linecap="round" stroke-linejoin="round"/></svg>')

app = QGuiApplication(sys.argv)
size = 256
img = QImage(size, size, QImage.Format.Format_ARGB32)
img.fill(Qt.GlobalColor.transparent)
p = QPainter(img)
p.setRenderHint(QPainter.RenderHint.Antialiasing)
tile = QPainterPath()
tile.addRoundedRect(QRectF(8, 8, size - 16, size - 16), 56, 56)
p.fillPath(tile, QColor('#12161B'))
p.setPen(QColor('#5AA6FF'))
pen = p.pen()
pen.setWidthF(10)
p.setPen(pen)
p.drawPath(tile)
QSvgRenderer(SVG.encode()).render(p, QRectF(28, 28, size - 56, size - 56))
p.end()
img.save(str(OUT))
print(f'wrote {OUT}')
