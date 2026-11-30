"""
Yer istasyonunun görünümü: açık, sade zemin; beyaz kartlar; tek vurgu rengi.
Uçak ekranları (pfd.py) gerçek avionik gibi koyu kalır.

Renkler tek yerde; diğer modüller buradan alır.
"""
from PyQt6 import QtGui

ACCENT = "#1f5fbf"
DANGER = "#c62828"
OK = "#0f7a4f"
WARN = "#b26a00"
MUTED = "#6b6b66"
INK = "#1d1d1b"
BG = "#f3f3f1"
CARD = "#ffffff"
LINE = "#e2e2de"

QSS = f"""
QMainWindow, QWidget#root {{ background: {BG}; }}
QToolTip {{ background: {INK}; color: white; border: none; padding: 4px 6px; }}

QGroupBox {{
    background: {CARD}; border: 1px solid {LINE}; border-radius: 8px;
    margin-top: 16px; padding: 12px 8px 8px 8px; font-weight: 600;
}}
QGroupBox::title {{
    subcontrol-origin: margin; left: 10px; top: 2px; padding: 0 2px; color: {MUTED};
}}

QPushButton {{
    background: {CARD}; color: {INK}; border: 1px solid #d4d4cf; border-radius: 6px; padding: 5px 10px;
}}
QPushButton:hover {{ background: #efefeb; }}
QPushButton:pressed {{ background: #e4e4df; }}
QPushButton:disabled {{ color: #a9a9a4; background: #f6f6f4; border-color: {LINE}; }}
QPushButton#primary {{ background: {ACCENT}; color: white; border: none; font-weight: 600; padding: 8px; }}
QPushButton#primary:hover {{ background: #1a52a6; }}
QPushButton#primary:disabled {{ background: #9fb5d8; color: #eef2f8; }}
QPushButton#danger {{ background: {DANGER}; color: white; border: none; font-weight: 600; padding: 8px; }}
QPushButton#danger:hover {{ background: #a82222; }}
QPushButton#danger:disabled {{ background: #e2a9a9; color: #fbeeee; }}
QPushButton#quiet {{ border: none; background: transparent; color: {ACCENT}; padding: 2px 4px; text-align: left; }}
QPushButton#quiet:hover {{ text-decoration: underline; }}

QLineEdit {{ background: {CARD}; border: 1px solid #d4d4cf; border-radius: 5px; padding: 3px 6px; }}
QLineEdit:focus {{ border-color: {ACCENT}; }}

QTableWidget, QListWidget, QTreeWidget, QPlainTextEdit {{
    background: {CARD}; border: 1px solid {LINE}; border-radius: 6px;
    selection-background-color: #dce7f7; selection-color: {INK};
}}
QHeaderView::section {{
    background: #f7f7f5; border: none; border-bottom: 1px solid {LINE}; padding: 4px 6px;
    font-weight: 600; color: {MUTED};
}}

QTabWidget::pane {{ border: none; }}
QTabBar::tab {{
    background: transparent; border: none; border-bottom: 2px solid transparent;
    padding: 8px 18px; margin-right: 2px; color: {MUTED}; font-weight: 600;
}}
QTabBar::tab:selected {{ color: {INK}; border-bottom: 2px solid {ACCENT}; }}
QTabBar::tab:hover:!selected {{ color: {INK}; }}

QSplitter::handle {{ background: transparent; }}
QStatusBar {{ color: {MUTED}; }}
"""


def banner_style(bg, pt=11):
    return f"background: {bg}; color: white; font: 600 {pt}pt 'Segoe UI'; padding: 7px 10px; border-radius: 6px;"


def apply(app):
    # Kutular, oklar, radyo/onay düğmeleri Fusion'un kendi çizimiyle kalır (QSS bunları bozuyor);
    # renkleri paletten.
    # Windows karanlık modunda Fusion'un paleti açık yazı veriyor (beyaz zeminde okunmuyor).
    try:
        from PyQt6 import QtCore
        app.styleHints().setColorScheme(QtCore.Qt.ColorScheme.Light)
    except AttributeError:      # Qt < 6.8
        pass
    app.setStyle("Fusion")
    pal = app.style().standardPalette()
    pal.setColor(QtGui.QPalette.ColorRole.Window, QtGui.QColor(BG))
    pal.setColor(QtGui.QPalette.ColorRole.Base, QtGui.QColor(CARD))
    pal.setColor(QtGui.QPalette.ColorRole.Text, QtGui.QColor(INK))
    pal.setColor(QtGui.QPalette.ColorRole.WindowText, QtGui.QColor(INK))
    pal.setColor(QtGui.QPalette.ColorRole.Highlight, QtGui.QColor(ACCENT))
    pal.setColor(QtGui.QPalette.ColorRole.Button, QtGui.QColor(CARD))
    pal.setColor(QtGui.QPalette.ColorRole.ButtonText, QtGui.QColor(INK))
    for role in (QtGui.QPalette.ColorRole.Text, QtGui.QPalette.ColorRole.WindowText,
                 QtGui.QPalette.ColorRole.ButtonText):
        pal.setColor(QtGui.QPalette.ColorGroup.Disabled, role, QtGui.QColor("#a9a9a4"))
    app.setPalette(pal)
    app.setFont(QtGui.QFont("Segoe UI", 9))
    app.setStyleSheet(QSS)
