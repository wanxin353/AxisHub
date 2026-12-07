from __future__ import annotations

import argparse
import os
import sys
from pathlib import Path


def main() -> int:
    parser = argparse.ArgumentParser(description="六轴机械臂 UART 上位机")
    parser.add_argument("--smoke-test", nargs="?", const="", metavar="SCREENSHOT", help="离屏仿真运行后保存截图并退出，不访问实际串口")
    parser.add_argument("--viewer", action="store_true")
    args = parser.parse_args()
    if args.smoke_test is not None:
        os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

    from PySide6.QtCore import QTimer
    from PySide6.QtGui import QFont, QFontDatabase
    from PySide6.QtWidgets import QApplication, QMessageBox
    from robot_arm.config import RobotConfig, ROOT
    from robot_arm.ui import MainWindow, STYLE

    app = QApplication(sys.argv[:1])
    app.setApplicationName("六轴机械臂控制台")
    app.setOrganizationName("RobotArm")
    # Windows' offscreen Qt platform does not always enumerate installed fonts.
    # Load the system font explicitly so smoke screenshots match the desktop UI.
    font_root = Path(os.environ.get("WINDIR", "C:/Windows")) / "Fonts"
    for font_file in ("msyh.ttc", "msyhbd.ttc", "segoeui.ttf", "segoeuib.ttf"):
        font_path = font_root / font_file
        if font_path.exists():
            QFontDatabase.addApplicationFont(str(font_path))
    app.setFont(QFont("Microsoft YaHei UI", 10))
    app.setStyle("Fusion")
    app.setStyleSheet(STYLE)
    warning = None
    try:
        config = RobotConfig.load()
    except Exception as exc:
        warning = str(exc)
        config = RobotConfig.default()
    window = MainWindow(config)
    window.show()
    if warning:
        window.add_log(f"配置读取失败：{warning}；使用内存默认值，原配置未覆盖。")
        # Loading a corrupt file must not silently repair or overwrite it.
        if args.smoke_test is None:
            QMessageBox.warning(window, "配置文件无法读取", f"{warning}\n\n当前载入默认参数。原文件未修改，请先打开「参数配置」核对并保存后再连接。")
            window.connect_button.setEnabled(False)
            original_edit = window.edit_config
            def repair_config():
                original_edit()
                try:
                    RobotConfig.load()
                    window.connect_button.setEnabled(True)
                except Exception:
                    pass
            window.config_button.clicked.disconnect()
            window.config_button.clicked.connect(repair_config)

    if args.smoke_test is not None:
        destination = Path(args.smoke_test) if args.smoke_test else ROOT / "work" / "ui-smoke.png"
        destination.parent.mkdir(parents=True, exist_ok=True)
        result = {"code": 0, "started": False}
        targets = [2.0, -1.0, 1.5, -2.0, 2.0, -1.5]
        def begin():
            try:
                window.controller.connect_controller(True)
            except Exception as exc:
                print(f"SMOKE ERROR: {exc}", flush=True)
                result["code"] = 1
                finish()
        def exercise():
            snap = window.snapshot
            if not snap.get("connected"):
                return
            axes = snap.get("axes", [])
            if not all(axis.get("enabled", False) for axis in axes):
                window.controller.enable_all(True)
                return
            if result["started"]:
                return
            if not snap.get("busy", False):
                result["started"] = True
                for card, value in zip(window.cards, targets):
                    card.target.setValue(value)
                window.controller.move_all(targets, 1.0)
        def finish():
            timer.stop()
            try:
                snap = window.snapshot
                axes = snap.get("axes", [])
                verified = (
                    snap.get("connected") and result["started"]
                    and not snap.get("busy") and not snap.get("latched")
                    and len(axes) == 6
                    and all(axis.get("enabled") and axis.get("online") and not axis.get("fault") for axis in axes)
                    and all(abs(axis.get("joint_deg", float("inf")) - target) < 0.02 for axis, target in zip(axes, targets))
                )
                if not verified:
                    result["code"] = 1
                    print("SMOKE ERROR: 仿真未通过连接、使能、停止锁定、空闲及六轴目标到位检查", flush=True)
                else:
                    print("SMOKE VERIFIED: six axes enabled and at target within 0.02 degrees", flush=True)
                saved = window.grab().save(str(destination))
                if not saved:
                    result["code"] = 1
                print(f"SMOKE SCREENSHOT: {destination}", flush=True)
            finally:
                window.close()
                app.exit(result["code"])
        timer = QTimer()
        timer.setInterval(180)
        timer.timeout.connect(exercise)
        timer.start()
        QTimer.singleShot(80, begin)
        QTimer.singleShot(4200, finish)
    if args.viewer:
        from robot_arm.viewer_bridge import start_viewer
        try:
            cleanup = start_viewer(window.controller, Path(__file__).resolve().parent.parent)
            app.aboutToQuit.connect(cleanup)
        except OSError as exc:
            QMessageBox.warning(window, "查看器启动失败", str(exc))
    return app.exec()


if __name__ == "__main__":
    raise SystemExit(main())
