#!/usr/bin/env python3
"""
Minimal ROS 2 Action Caller GUI (PySide6) for robokudo_msgs/Query on /robokudo/query

Features:
- Connect to action server
- Send an (empty/default) goal
- Show feedback (JSON)
- Cancel active goal
- Show result (JSON)
"""

import sys
import json
from typing import Optional

from PySide6.QtCore import QThread, Signal, Slot
from PySide6.QtWidgets import (
    QApplication,
    QMainWindow,
    QWidget,
    QVBoxLayout,
    QHBoxLayout,
    QPushButton,
    QLabel,
    QTextEdit,
    QLineEdit,
    QMessageBox,
    QGroupBox,
)

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rosidl_runtime_py.convert import message_to_ordereddict

from robokudo_msgs.action import Query


class RosActionThread(QThread):
    # UI-facing signals (Qt thread-safe)
    status = Signal(str)
    connected = Signal(bool, str)
    goal_accepted = Signal(bool, str)
    feedback = Signal(dict)
    result = Signal(dict)
    cancelled = Signal(bool, str)

    def __init__(self, action_name: str):
        super().__init__()
        self._action_name = action_name

        self._running = True
        self._node: Optional[Node] = None
        self._client: Optional[ActionClient] = None
        self._goal_handle = None

    # ---------- QThread entry ----------
    def run(self):
        try:
            rclpy.init()
        except Exception as e:
            self.connected.emit(False, f"rclpy.init() failed: {e}")
            return

        try:
            self._node = Node("robokudo_query_gui")
            self._client = ActionClient(self._node, Query, self._action_name)
            self.status.emit("ROS node created")

            # Don't block forever here; user can hit Connect
            # but we can do an initial short check.
            if self._client.wait_for_server(timeout_sec=1.0):
                self.connected.emit(True, f"Connected to {self._action_name}")
            else:
                self.connected.emit(False, f"Server not available yet: {self._action_name}")

            # Spin loop
            while self._running and rclpy.ok():
                rclpy.spin_once(self._node, timeout_sec=0.1)

        except Exception as e:
            self.status.emit(f"ROS thread error: {e}")
        finally:
            try:
                if self._node is not None:
                    self._node.destroy_node()
            except Exception:
                pass
            try:
                if rclpy.ok():
                    rclpy.shutdown()
            except Exception:
                pass

    def stop(self):
        self._running = False

    # ---------- Actions called from GUI ----------
    @Slot()
    def connect_server(self):
        if not self._client:
            self.connected.emit(False, "ActionClient not ready (ROS thread not initialized yet)")
            return
        try:
            self.status.emit(f"Connecting to {self._action_name} ...")
            ok = self._client.wait_for_server(timeout_sec=2.0)
            if ok:
                self.connected.emit(True, f"Connected to {self._action_name}")
            else:
                self.connected.emit(False, f"Action server not available: {self._action_name}")
        except Exception as e:
            self.connected.emit(False, f"Connect failed: {e}")

    @Slot()
    def send_empty_goal(self):
        if not self._client:
            self.goal_accepted.emit(False, "ActionClient not ready")
            return
        if not self._client.server_is_ready():
            self.goal_accepted.emit(False, "Action server not ready (connect first)")
            return
        if self._goal_handle is not None:
            self.goal_accepted.emit(False, "A goal is already active (cancel it first)")
            return

        try:
            goal_msg = Query.Goal()  # default/empty goal
            self.status.emit("Sending goal...")

            future = self._client.send_goal_async(goal_msg, feedback_callback=self._on_feedback)
            future.add_done_callback(self._on_goal_response)

        except Exception as e:
            self.goal_accepted.emit(False, f"Failed to send goal: {e}")

    @Slot()
    def cancel_active_goal(self):
        if self._goal_handle is None:
            self.cancelled.emit(False, "No active goal to cancel")
            return
        try:
            self.status.emit("Cancelling goal...")
            future = self._goal_handle.cancel_goal_async()
            future.add_done_callback(self._on_cancel_response)
        except Exception as e:
            self.cancelled.emit(False, f"Cancel failed: {e}")

    # ---------- Internal callbacks (run in ROS thread) ----------
    def _on_feedback(self, feedback_msg):
        try:
            fb = dict(message_to_ordereddict(feedback_msg.feedback))
            self.feedback.emit(fb)
        except Exception as e:
            self.status.emit(f"Feedback parse error: {e}")

    def _on_goal_response(self, future):
        try:
            self._goal_handle = future.result()
            if not self._goal_handle.accepted:
                self._goal_handle = None
                self.goal_accepted.emit(False, "Goal rejected by server")
                return

            self.goal_accepted.emit(True, "Goal accepted")
            self.status.emit("Waiting for result...")

            result_future = self._goal_handle.get_result_async()
            result_future.add_done_callback(self._on_result)

        except Exception as e:
            self._goal_handle = None
            self.goal_accepted.emit(False, f"Goal response error: {e}")

    def _on_result(self, future):
        try:
            res = future.result().result
            res_dict = dict(message_to_ordereddict(res))
            self.result.emit(res_dict)
            self.status.emit("Result received")
        except Exception as e:
            self.status.emit(f"Result error: {e}")
        finally:
            self._goal_handle = None

    def _on_cancel_response(self, future):
        try:
            response = future.result()
            if response.goals_canceling:
                self.cancelled.emit(True, "Cancel request accepted")
            else:
                self.cancelled.emit(False, "Cancel request rejected")
        except Exception as e:
            self.cancelled.emit(False, f"Cancel response error: {e}")
        finally:
            # Even if cancel is accepted, result may still come later depending on server.
            # We keep goal_handle around until result arrives OR you can clear it here.
            # Clearing here makes UI simpler; server may still publish a result though.
            self._goal_handle = None


class MainWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("robokudo Query Action Caller (ROS 2)")
        self.setMinimumSize(900, 650)

        # Fixed defaults you gave
        self.action_name = "/robokudo/query"

        self._connected = False
        self._goal_active = False

        self._build_ui()

        # Start ROS thread
        self.ros = RosActionThread(action_name=self.action_name)
        self._wire_ros_signals()
        self.ros.start()

    def _build_ui(self):
        root = QWidget()
        self.setCentralWidget(root)
        layout = QVBoxLayout(root)

        # Connection row
        conn_row = QHBoxLayout()
        conn_row.addWidget(QLabel("Action name:"))
        self.action_name_edit = QLineEdit(self.action_name)
        self.action_name_edit.setReadOnly(True)  # fixed for now
        conn_row.addWidget(self.action_name_edit)

        self.btn_connect = QPushButton("Connect")
        self.btn_connect.clicked.connect(self._on_connect_clicked)
        conn_row.addWidget(self.btn_connect)

        layout.addLayout(conn_row)

        self.lbl_status = QLabel("Starting ROS thread...")
        layout.addWidget(self.lbl_status)

        # Buttons
        btn_row = QHBoxLayout()
        self.btn_send = QPushButton("Send Goal")
        self.btn_send.setEnabled(False)
        self.btn_send.clicked.connect(self._on_send_clicked)
        btn_row.addWidget(self.btn_send)

        self.btn_cancel = QPushButton("Cancel Goal")
        self.btn_cancel.setEnabled(False)
        self.btn_cancel.clicked.connect(self._on_cancel_clicked)
        btn_row.addWidget(self.btn_cancel)

        layout.addLayout(btn_row)

        # Feedback / Result
        out_row = QHBoxLayout()

        fb_group = QGroupBox("Feedback")
        fb_layout = QVBoxLayout(fb_group)
        self.txt_feedback = QTextEdit()
        self.txt_feedback.setReadOnly(True)
        fb_layout.addWidget(self.txt_feedback)
        out_row.addWidget(fb_group)

        res_group = QGroupBox("Result")
        res_layout = QVBoxLayout(res_group)
        self.txt_result = QTextEdit()
        self.txt_result.setReadOnly(True)
        res_layout.addWidget(self.txt_result)
        out_row.addWidget(res_group)

        layout.addLayout(out_row)

    def _wire_ros_signals(self):
        self.ros.status.connect(self._set_status)
        self.ros.connected.connect(self._on_connected)
        self.ros.goal_accepted.connect(self._on_goal_accepted)
        self.ros.feedback.connect(self._on_feedback)
        self.ros.result.connect(self._on_result)
        self.ros.cancelled.connect(self._on_cancelled)

    # ---------- GUI -> ROS thread ----------
    def _on_connect_clicked(self):
        self.btn_connect.setEnabled(False)
        self._set_status(f"Connecting to {self.action_name} ...")
        self.ros.connect_server()

    def _on_send_clicked(self):
        self.txt_feedback.clear()
        self.txt_result.clear()
        self.btn_send.setEnabled(False)
        self.btn_cancel.setEnabled(True)
        self._goal_active = True
        self._set_status("Sending goal...")
        self.ros.send_empty_goal()

    def _on_cancel_clicked(self):
        self.btn_cancel.setEnabled(False)
        self._set_status("Cancelling goal...")
        self.ros.cancel_active_goal()

    # ---------- ROS thread -> GUI ----------
    @Slot(str)
    def _set_status(self, msg: str):
        self.lbl_status.setText(msg)

    @Slot(bool, str)
    def _on_connected(self, ok: bool, msg: str):
        self._connected = ok
        self._set_status(msg)
        self.btn_connect.setEnabled(True)
        self.btn_send.setEnabled(ok and not self._goal_active)
        self.btn_cancel.setEnabled(self._goal_active)

        if not ok:
            # not fatal; user can retry connect
            pass

    @Slot(bool, str)
    def _on_goal_accepted(self, ok: bool, msg: str):
        self._set_status(msg)
        if not ok:
            self._goal_active = False
            self.btn_send.setEnabled(self._connected)
            self.btn_cancel.setEnabled(False)
            QMessageBox.warning(self, "Goal", msg)

    @Slot(dict)
    def _on_feedback(self, fb: dict):
        self.txt_feedback.setText(json.dumps(fb, indent=2))

    @Slot(dict)
    def _on_result(self, res: dict):
        self.txt_result.setText(json.dumps(res, indent=2))
        self._goal_active = False
        self.btn_cancel.setEnabled(False)
        self.btn_send.setEnabled(self._connected)
        self._set_status("Result received")

    @Slot(bool, str)
    def _on_cancelled(self, ok: bool, msg: str):
        self._set_status(msg)
        self._goal_active = False
        self.btn_cancel.setEnabled(False)
        self.btn_send.setEnabled(self._connected)

        if not ok:
            QMessageBox.warning(self, "Cancel", msg)

    def closeEvent(self, event):
        try:
            self.ros.stop()
            self.ros.quit()
            self.ros.wait(2000)
        except Exception:
            pass
        event.accept()


def main():
    app = QApplication(sys.argv)
    w = MainWindow()
    w.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
