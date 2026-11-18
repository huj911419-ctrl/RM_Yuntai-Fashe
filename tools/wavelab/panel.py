"""Project parameter and offline experiment page embedded in the user's WaveLab."""
from __future__ import annotations

import json
from datetime import datetime
from pathlib import Path

from PySide6 import QtCore, QtWidgets as W

from .parameters import FIELDS, ParameterClient, candidate_bits

ROOT = Path(__file__).resolve().parents[2]


def new_output(label):
    path = ROOT / "logs" / "wavelab" / (datetime.now().astimezone().strftime("%Y%m%d-%H%M%S-%f") + "-" + label)
    path.parent.mkdir(parents=True, exist_ok=True)
    return path


def save_json(path, value):
    with Path(path).open("x", encoding="utf-8") as stream:
        json.dump(value, stream, ensure_ascii=False, indent=2, allow_nan=False)
        stream.write("\n")


class Job(QtCore.QThread):
    result = QtCore.Signal(object)
    error = QtCore.Signal(str)
    line = QtCore.Signal(str)

    def __init__(self, action, parent=None):
        super().__init__(parent)
        self.action = action

    def run(self):
        try:
            self.result.emit(self.action(self.line.emit))
        except Exception as error:
            self.error.emit(str(error))


class ProjectPanel(W.QWidget):
    def __init__(self, window):
        super().__init__(window)
        self.window = window
        self.baseline = None
        self.snapshot_port = None
        self.job = None
        self.plan_path = None
        self.manifests = []
        self.editors = []
        layout = W.QVBoxLayout(self)
        title = W.QLabel("云台与摩擦轮 · 参数工作台")
        title.setStyleSheet("font-size: 23px; font-weight: 600; margin: 6px 0;")
        layout.addWidget(title)
        self.note = W.QLabel("参数整组写入 RAM 并读回核对；设备保持各自授权规则。离线搜索只运行假设模型。")
        self.note.setWordWrap(True)
        layout.addWidget(self.note)
        connection = W.QHBoxLayout()
        self.profile = W.QComboBox()
        self.profile.addItem("三摩擦轮", "friction")
        self.profile.addItem("双轴云台", "gimbal")
        self.port = W.QComboBox(); self.port.setEditable(True)
        self.port.setMinimumWidth(280)
        self.port.setPlaceholderText("选择实际 /dev/serial/by-id/... 设备")
        self.port.lineEdit().setPlaceholderText("选择实际 /dev/serial/by-id/... 设备")
        self.scan = W.QPushButton("列出串口")
        self.read_button = W.QPushButton("读取设备参数")
        for widget in (self.profile, self.port, self.scan, self.read_button):
            connection.addWidget(widget)
        layout.addLayout(connection)
        self.identity = W.QLabel("尚未连接 · 打开此页面不会访问设备。连接前关闭其他占用该串口的工具。")
        self.identity.setWordWrap(True)
        layout.addWidget(self.identity)
        self.table = W.QTableWidget(0, 4)
        self.table.setHorizontalHeaderLabels(["参数", "单位", "设备读回", "候选值"])
        self.table.horizontalHeader().setSectionResizeMode(W.QHeaderView.Stretch)
        self.table.verticalHeader().hide()
        self.table.setMinimumHeight(230)
        layout.addWidget(self.table, 3)
        self.scope_note = W.QLabel()
        self.scope_note.setWordWrap(True)
        layout.addWidget(self.scope_note)
        actions = W.QHBoxLayout()
        self.reset_button = W.QPushButton("撤销表格修改")
        self.save_button = W.QPushButton("保存基线与候选")
        self.load_button = W.QPushButton("载入候选文件")
        self.apply_button = W.QPushButton("停用态提交整组参数")
        for widget in (self.reset_button, self.save_button, self.load_button, self.apply_button):
            actions.addWidget(widget)
        layout.addLayout(actions)
        experiment = W.QGroupBox("自动调参 · 离线验证")
        experiment_layout = W.QVBoxLayout(experiment)
        self.auto_note = W.QLabel("真实控制算法 + 假设电机模型；有界搜索、独立工况复测、失败保留基线。结果不写设备。")
        self.auto_note.setWordWrap(True)
        experiment_layout.addWidget(self.auto_note)
        offline_actions = W.QHBoxLayout()
        self.plan_button = W.QPushButton("选择搜索计划 JSON")
        self.default_button = W.QPushButton("使用默认仿真计划")
        self.auto_button = W.QPushButton("运行离线自动调参")
        self.import_button = W.QPushButton("导入板端冻结记录")
        for widget in (self.plan_button, self.default_button, self.auto_button, self.import_button):
            offline_actions.addWidget(widget)
        experiment_layout.addLayout(offline_actions)
        self.capture_button = W.QPushButton("从当前 USB 读取已冻结记录")
        experiment_layout.addWidget(self.capture_button)
        sessions = W.QHBoxLayout()
        self.sessions = W.QComboBox()
        self.open_button = W.QPushButton("在 WaveLab 中分析")
        sessions.addWidget(self.sessions, 1); sessions.addWidget(self.open_button)
        experiment_layout.addLayout(sessions)
        layout.addWidget(experiment)
        self.log = W.QPlainTextEdit(); self.log.setReadOnly(True)
        self.log.setMaximumBlockCount(500); self.log.setMaximumHeight(135)
        layout.addWidget(self.log, 1)
        self.controls = [self.profile, self.port, self.scan, self.read_button,
                         self.reset_button, self.save_button, self.load_button, self.apply_button,
                         self.plan_button, self.default_button, self.auto_button,
                         self.import_button, self.capture_button, self.sessions, self.open_button]
        self.profile.currentIndexChanged.connect(self.profile_changed)
        self.port.currentTextChanged.connect(self.invalidate)
        self.scan.clicked.connect(self.scan_ports)
        self.read_button.clicked.connect(self.read_parameters)
        self.reset_button.clicked.connect(self.populate)
        self.save_button.clicked.connect(self.save_candidates)
        self.load_button.clicked.connect(self.load_candidates)
        self.apply_button.clicked.connect(self.apply_parameters)
        self.plan_button.clicked.connect(self.choose_plan)
        self.default_button.clicked.connect(self.default_plan)
        self.auto_button.clicked.connect(self.autotune)
        self.import_button.clicked.connect(self.import_record)
        self.capture_button.clicked.connect(self.capture_record)
        self.open_button.clicked.connect(self.open_session)
        self.profile_changed()

    def kind(self):
        return self.profile.currentData()

    def busy(self):
        return self.job is not None and self.job.isRunning()

    def invalidate(self, *_):
        self.baseline = None
        self.snapshot_port = None
        self.apply_button.setEnabled(False); self.save_button.setEnabled(False)
        self.reset_button.setEnabled(False); self.load_button.setEnabled(False)
        self.identity.setText("尚未读取当前设备参数；请明确选择端口与固件类型。")
        self.populate()

    def profile_changed(self, *_):
        self.set_sessions([])
        self.plan_path = None
        self.default_plan()
        self.invalidate()
        self.scope_note.setText(
            "本次可写：三轮各 Kp/Ki/Kd、电流指令限幅与公共斜坡。CAN/ID、方向、硬件上限保持板端配置。"
            if self.kind() == "friction" else
            "本次可写：Yaw/Pitch 各角度 P、速度 PI。重力、惯量、滤波、安装方向与硬件限位需专门测量和后续接口。")

    def populate(self):
        self.editors.clear()
        fields = FIELDS[self.kind()]
        self.table.setRowCount(len(fields))
        for row, (name, unit, _, _) in enumerate(fields):
            value = self.baseline.values[row] if self.baseline else None
            for col, text in enumerate((name, unit, "—" if value is None else format(value, ".9g"))):
                item = W.QTableWidgetItem(text)
                item.setFlags(item.flags() & ~QtCore.Qt.ItemIsEditable)
                self.table.setItem(row, col, item)
            editor = W.QLineEdit("" if value is None else format(value, ".9g"))
            editor.setPlaceholderText("读取后编辑")
            editor.setEnabled(value is not None)
            self.table.setCellWidget(row, 3, editor); self.editors.append(editor)

    def scan_ports(self):
        try:
            from serial.tools import list_ports
            self.port.clear()
            for port in list_ports.comports():
                self.port.addItem(port.device)
            self.port.setCurrentIndex(-1)
            self.port.setEditText("")
            self.log.appendPlainText("已列出端口；请核对设备，尚未打开任何串口。")
        except Exception as error:
            self.failed(str(error))

    def start_job(self, action, done, *, replaces_sessions=False):
        if self.busy(): return
        if replaces_sessions:
            self.set_sessions([])
        for widget in self.controls: widget.setEnabled(False)
        self.table.setEnabled(False)
        self.job = Job(action, self)
        self.job.line.connect(self.log.appendPlainText)
        self.job.result.connect(done)
        self.job.error.connect(self.failed)
        self.job.finished.connect(self.finish_job)
        self.job.start()

    def finish_job(self):
        for widget in self.controls: widget.setEnabled(True)
        self.table.setEnabled(True)
        for widget in (self.apply_button, self.save_button, self.load_button, self.reset_button):
            widget.setEnabled(self.baseline is not None)
        self.open_button.setEnabled(bool(self.manifests))

    def failed(self, error):
        # A failed write or response must not leave a stale baseline actionable.
        self.invalidate()
        self.log.appendPlainText("失败：" + error)

    def device_job(self, port, profile, baseline=None, values=None):
        def action(emit):
            import serial
            folder = new_output(profile + ("-apply" if baseline else "-read"))
            folder.mkdir()
            result = {"complete": False, "port": port, "profile": profile,
                      "actuator_commands_sent": False, "storage": "RAM"}
            try:
                with (folder / "protocol.txt").open("x", encoding="utf-8") as log:
                    def trace(line):
                        log.write(line + "\n"); log.flush()
                        if line.startswith("TX param field"): return
                        emit(line)
                    with serial.Serial(port, baudrate=115200, timeout=.02,
                                       write_timeout=.2, exclusive=True) as device:
                        client = ParameterClient(device, profile, emit=trace)
                        client.connect()
                        if baseline is None:
                            snapshot = client.read()
                        else:
                            save_json(folder / "before.json", baseline.document())
                            save_json(folder / "requested.json", {"values": values})
                            snapshot = client.apply(baseline, values)
                        save_json(folder / "readback.json", snapshot.document())
                        result["complete"] = True
                emit("参数与协议记录：" + str(folder))
                return snapshot
            except Exception as error:
                result["error"] = str(error)
                raise
            finally:
                save_json(folder / "result.json", result)
        return action

    def ready(self, snapshot):
        self.baseline = snapshot
        self.snapshot_port = self.port.currentText().strip()
        self.identity.setText(f"{snapshot.profile} · MCU {snapshot.uid} · 修订 {snapshot.revision} · RAM 已读回核对")
        self.populate()

    def read_parameters(self):
        port = self.port.currentText().strip()
        if not port:
            self.log.appendPlainText("请选择实际端口；不会自动选择设备。")
            return
        self.start_job(self.device_job(port, self.kind()), self.ready)

    def edited_values(self):
        values = [float(editor.text().strip()) for editor in self.editors]
        candidate_bits(self.kind(), values)
        return values

    def apply_parameters(self):
        if self.baseline is None: return
        try:
            values = self.edited_values()
        except ValueError as error:
            self.log.appendPlainText(str(error)); return
        port = self.port.currentText().strip()
        if port != self.snapshot_port:
            self.failed("端口已改变，请重新读取"); return
        # This explicit button click is the parameter-write action. It does not
        # stop/rearm hardware or accept an offline optimizer's result implicitly.
        self.start_job(self.device_job(port, self.kind(), self.baseline, values), self.ready)

    def save_candidates(self):
        if self.baseline is None: return
        try:
            values = self.edited_values()
            folder = new_output(self.kind() + "-candidate"); folder.mkdir()
            save_json(folder / "baseline.json", self.baseline.document())
            save_json(folder / "candidate.json", {"schema": "wavelab-candidate/1",
                      "profile": self.kind(), "values": values,
                      "baseline_revision": self.baseline.revision, "applied": False,
                      "units": [field[1] for field in FIELDS[self.kind()]],
                      "fields": [field[0] for field in FIELDS[self.kind()]]})
            self.log.appendPlainText("已保存候选，未写设备：" + str(folder))
        except (OSError, ValueError) as error:
            self.log.appendPlainText(str(error))

    def load_candidates(self):
        if self.baseline is None: return
        path, _ = W.QFileDialog.getOpenFileName(self, "载入待审阅的候选，不写设备", str(ROOT / "logs"), "JSON (*.json)")
        if not path: return
        try:
            def unique(pairs):
                result = {}
                for key, value in pairs:
                    if key in result: raise ValueError("候选文件有重复字段")
                    result[key] = value
                return result
            with Path(path).open("rb") as source:
                raw = source.read(16385)
            if len(raw) > 16384: raise ValueError("候选文件超过 16 KiB")
            data = json.loads(raw, object_pairs_hook=unique)
            fields = FIELDS[self.kind()]
            if not isinstance(data, dict) or set(data) != {
                "schema", "profile", "values", "baseline_revision", "applied", "units", "fields"
            } or data.get("schema") != "wavelab-candidate/1" or data.get("profile") != self.kind() or \
                    data.get("fields") != [f[0] for f in fields] or data.get("units") != [f[1] for f in fields] or \
                    data.get("applied") is not False:
                raise ValueError("候选文件类型、字段或单位不符")
            values = data["values"]
            if not isinstance(values, list): raise ValueError("候选值必须为数组")
            candidate_bits(self.kind(), values)
            # File provenance is not a current device baseline. Keep the fresh
            # device snapshot and require the separate explicit apply action.
            for editor, value in zip(self.editors, values):
                editor.setText(format(value, ".9g"))
            self.log.appendPlainText("候选已载入待审阅；设备基线未改变，未写设备：" + path)
        except (OSError, ValueError, TypeError) as error:
            self.log.appendPlainText("载入失败：" + str(error))

    def choose_plan(self):
        path, _ = W.QFileDialog.getOpenFileName(self, "选择有界离线搜索计划", str(ROOT), "JSON (*.json)")
        if path:
            self.plan_path = Path(path)
            self.auto_note.setText("假设模型搜索计划：" + path + "；结果不会写入设备。")

    def default_plan(self):
        self.plan_path = None
        self.auto_note.setText("默认假设模型计划：" + ("摩擦轮 PI 9 个候选" if self.kind() == "friction" else "云台 P/PI 36 个候选") +
                              "。独立工况复测后选优或保留基线；不代表实机推荐值。")

    def autotune(self):
        from .autotune import run_autotune, load_plan
        profile, plan_path = self.kind(), self.plan_path
        binary = ROOT / "build/host-tests/tuning_runner"
        if not binary.is_file():
            self.log.appendPlainText("请先构建主机测试：cmake -S tests -B build/host-tests && cmake --build build/host-tests -j8")
            return
        folder = new_output(profile + "-offline-search")
        def action(emit):
            emit("开始有界离线搜索，未打开串口。")
            return run_autotune(profile, folder, binary, load_plan(plan_path) if plan_path else None)
        def done(report):
            self.log.appendPlainText("离线搜索完成：" + str(report.get("selection_reason", "请查看报告")) +
                                     "；报告：" + str(folder / "report.json"))
            self.set_sessions([Path(path) for path in report["wave_sessions"]])
        self.start_job(action, done, replaces_sessions=True)

    def import_record(self):
        from .export_session import export_session
        source, _ = W.QFileDialog.getOpenFileName(self, "选择完整冻结记录 scope.txt / record.txt", str(ROOT / "logs"), "Text (*.txt);;All (*)")
        if not source: return
        origin, ok = W.QInputDialog.getItem(self, "记录来源", "明确记录来源；设备记录仍需质量与实物核验", ["设备记录（尚未验收）", "合成/仿真记录"], 0, False)
        if not ok: return
        profile, synthetic = self.kind(), origin.startswith("合成")
        folder = new_output(profile + "-import")
        def action(emit):
            paths = export_session(profile, Path(source), folder, synthetic)
            emit(f"导出 {len(paths)} 个有效连续段；原文与排除原因：{folder}")
            return paths
        self.start_job(action, self.set_sessions, replaces_sessions=True)

    def capture_record(self):
        port, profile = self.port.currentText().strip(), self.kind()
        if not port:
            self.log.appendPlainText("请先选择实际设备端口。")
            return
        folder = new_output(profile + "-frozen")
        def action(emit):
            import serial
            from .export_session import export_session
            if profile == "friction":
                from friction.capture_scope import collect
            else:
                from gimbal.capture_records import collect
            folder.mkdir()
            result = {"complete": False, "hardware_validated": False,
                      "actuator_commands_sent": False, "freeze_requested": False}
            lines = []
            try:
                with (folder / "capture.txt").open("x", encoding="utf-8") as raw:
                    def trace(line):
                        lines.append(line); raw.write(line + "\n"); raw.flush()
                    with serial.Serial(port, baudrate=115200, timeout=.02,
                                       write_timeout=.2, exclusive=True) as device:
                        result.update(collect(device, trace))
                source = folder / "record.txt"
                source.write_text(result.pop("scope_text", "\n".join(lines) + "\n"), encoding="utf-8")
                paths = export_session(profile, source, folder / "analysis", False)
                emit(f"已保存冻结记录与 {len(paths)} 个分析段：{folder}")
                return paths
            except Exception as error:
                result["complete"] = False; result["error"] = str(error)
                raise
            finally:
                save_json(folder / "capture.json", result)
        self.start_job(action, self.set_sessions, replaces_sessions=True)

    def set_sessions(self, paths):
        self.manifests = list(paths)
        self.sessions.clear()
        for path in self.manifests:
            self.sessions.addItem(Path(path).parent.name, str(path))
        self.open_button.setEnabled(bool(paths))

    def open_session(self):
        path = self.sessions.currentData()
        if path:
            self.window.load_path(Path(path))
            self.window.tabs.setCurrentWidget(self.window.wave_page)
