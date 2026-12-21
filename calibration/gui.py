"""Chinese console for non-actuating workflows."""

import sys
from pathlib import Path
from datetime import datetime
from PySide6.QtWidgets import (
    QApplication,
    QWidget,
    QVBoxLayout,
    QGridLayout,
    QLabel,
    QLineEdit,
    QPlainTextEdit,
    QPushButton,
    QFormLayout,
)
from PySide6.QtCore import QProcess
import json


def load(path):
    return json.loads(path.read_text(encoding="utf8"))


class Panel(QWidget):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("OpenArm  ·  眼在手外标定")
        self.resize(860, 620)
        layout = QVBoxLayout(self)
        layout.addWidget(QLabel("右臂标定   /   此界面不使能电机。真机执行仅限终端。"))
        fields = QFormLayout()
        self.inputs = {}
        for k, t, v in [
            ("config", "标定配置", "calibration/config.json"),
            ("hardware", "七轴配置", "real_robot/config/hardware.json"),
            ("out", "采集或求解目录", "runs/session01"),
            ("source", "粗标定目录", "runs/coarse"),
            ("plan", "轨迹文件", "runs/plan.json"),
        ]:
            self.inputs[k] = QLineEdit(v)
            fields.addRow(t, self.inputs[k])
        layout.addLayout(fields)
        grid = QGridLayout()
        for i, (mode, title) in enumerate(
            [
                ("demo", "离线自检"),
                ("camera", "相机与角点"),
                ("probe", "只读关节"),
                ("manual", "静态采集"),
                ("coarse", "粗姿态规划"),
                ("fine", "精姿态规划"),
                ("preview", "轨迹预演"),
                ("solve", "求解与验证"),
            ]
        ):
            b = QPushButton(title)
            b.clicked.connect(lambda _, m=mode: self.start(m))
            grid.addWidget(b, i // 4, i % 4)
        layout.addLayout(grid)
        layout.addWidget(
            QLabel("采集窗口按 F 记录求解姿态，V 记录独立验证，Q 退出。退出后再求解。")
        )
        self.log = QPlainTextEdit()
        self.log.setReadOnly(True)
        layout.addWidget(self.log)
        self.p = QProcess(self)
        self.p.setProcessChannelMode(QProcess.MergedChannels)
        self.p.readyReadStandardOutput.connect(
            lambda: self.log.appendPlainText(
                bytes(self.p.readAllStandardOutput()).decode("utf8", "replace")
            )
        )
        self.p.finished.connect(self.finished)

    def start(self, mode):
        if self.p.state() != QProcess.NotRunning:
            return
        params = {k: v.text() for k, v in self.inputs.items()}
        if mode == "demo":
            params["out"] = "runs/demo_" + datetime.now().strftime("%Y%m%d_%H%M%S")
        self.target = (
            Path(params["out"]) / "result.json" if mode in ("solve", "demo") else None
        )
        self.log.appendPlainText("启动 " + mode + "  " + params["out"])
        self.p.start(
            sys.executable,
            ["-u", "-m", "calibration", mode]
            + [x for k, v in params.items() for x in ("--" + k, v)],
        )

    def finished(self, code, status):
        self.log.appendPlainText("完成" if code == 0 else "失败，请检查上方日志")
        if code == 0 and self.target and self.target.exists():
            d = load(self.target)
            if d["test"]:
                self.log.appendPlainText(
                    "验证均值 (mm, °, px) " + str(d["test"]["summary"]["mean"])
                )
            else:
                self.log.appendPlainText("缺少独立验证，不能作为验收结果")
            self.log.appendPlainText(str(self.target))


if __name__ == "__main__":
    app = QApplication(sys.argv)
    panel = Panel()
    panel.show()
    sys.exit(app.exec())
