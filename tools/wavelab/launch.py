#!/usr/bin/env python3
"""Launch the existing WaveLab with this repository's independent project page."""
import argparse
import importlib.util
import os
from pathlib import Path
import sys


def locate_root(value=None):
    selected = value or os.environ.get("WAVELAB_ROOT")
    if selected:
        root = Path(selected).expanduser().resolve()
    else:
        candidates = [path for path in (Path.home() / "Documents/Codex").glob("*/*/outputs/embedded-wave-lab")
                      if (path / "workbench/app.py").is_file()]
        if len(candidates) != 1:
            raise ValueError("请用 --wavelab-root 或 WAVELAB_ROOT 指定已有 WaveLab 源码目录")
        root = candidates[0]
    if not (root / "workbench/app.py").is_file():
        raise ValueError("找不到 workbench/app.py")
    return root


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--wavelab-root", type=Path)
    parser.add_argument("--smoke-output", type=Path, help="offline UI screenshot; no port enumeration or connection")
    args = parser.parse_args()
    root = locate_root(args.wavelab_root)
    python = os.environ.get("WAVELAB_PYTHON")
    if not python:
        adjacent = root.parent.parent / "work/venv/bin/python"
        if adjacent.is_file(): python = str(adjacent)
    # Reuse WaveLab's existing dependencies, with no installs or environment edits.
    if importlib.util.find_spec("PySide6") is None:
        if python and not os.environ.get("FASHE_WAVELAB_REEXEC"):
            env = dict(os.environ, FASHE_WAVELAB_REEXEC="1")
            os.execve(python, [python, str(Path(__file__).resolve()), *sys.argv[1:]], env)
        parser.error("当前 Python 缺少 PySide6；设置 WAVELAB_PYTHON 指向 WaveLab 的 Python")
    if args.smoke_output:
        os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    sys.path[:0] = [str(root), str(Path(__file__).resolve().parents[1])]
    from PySide6 import QtCore, QtWidgets as W
    import pyqtgraph as pg
    from workbench.app import MainWindow
    from wavelab.panel import ProjectPanel

    class ProjectWindow(MainWindow):
        def __init__(self):
            super().__init__()
            self.setWindowTitle("WaveLab · 云台与摩擦轮")
            self.project_panel = ProjectPanel(self)
            self.tabs.insertTab(0, self.project_panel, "项目参数")
            self.tabs.setCurrentWidget(self.project_panel)
            self.nav_buttons[0].setText("项目参数")
            self.nav_buttons[1].hide()
            # The project's parameter job exclusively owns its USB connection.
            # General WaveLab serial tools remain available in the original app.
            for panel in (self.live_panel, self.debug_panel):
                self.tabs.setTabEnabled(self.tabs.indexOf(panel), False)
                panel.setEnabled(False)
            self.resize(1280, 950)
            self.workspace_changed()

        def navigate(self, target):
            if hasattr(self, "project_panel") and target in (0, 1):
                self.tabs.setCurrentWidget(self.project_panel)
            elif hasattr(self, "project_panel") and target == 2:
                self.tabs.setCurrentWidget(self.wave_page)
            else:
                super().navigate(target)

        def workspace_changed(self, *_):
            super().workspace_changed()
            if hasattr(self, "project_panel") and self.tabs.currentWidget() is self.project_panel:
                self.analysis_sidebar.hide()
                self.banner.hide()
                for widget in [*self.stat_cards, *self.buttons]: widget.hide()
                for index, button in enumerate(self.nav_buttons): button.setChecked(index == 0)
                self.statusBar().showMessage("项目参数 · RAM 事务 / 原始记录 / 离线自动调参")

        def closeEvent(self, event):
            if self.project_panel.busy():
                self.statusBar().showMessage("正在完成有界操作并保存结果，请稍候再关闭。")
                event.ignore()
                return
            super().closeEvent(event)

    application = W.QApplication.instance() or W.QApplication(sys.argv[:1])
    application.setApplicationName("WaveLab · 云台与摩擦轮")
    application.setStyle("Fusion")
    pg.setConfigOptions(antialias=False, useOpenGL=False)
    window = ProjectWindow(); window.show()
    if args.smoke_output:
        args.smoke_output.parent.mkdir(parents=True, exist_ok=True)
        def screenshot():
            if not window.grab().save(str(args.smoke_output)):
                raise RuntimeError("无法保存界面截图")
            window.close()
        QtCore.QTimer.singleShot(700, screenshot)
    return application.exec()


if __name__ == "__main__":
    raise SystemExit(main())
