#!/usr/bin/env python3
"""ROS wrench monitor with asynchronous software-zero controls."""

import argparse
import math
from pathlib import Path
import signal
import sys
import threading
import time

import numpy as np
from PyQt5 import QtCore, QtWidgets
from matplotlib.backends.backend_qtagg import FigureCanvasQTAgg
from matplotlib.figure import Figure
import rclpy
from geometry_msgs.msg import WrenchStamped
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.utilities import remove_ros_args

from .monitor_data import Sample, SOURCES, WrenchHistory, paired, receive_rate, statistics
from .zero_control import ZeroControl
from .monitor_calibration import load_monitor_context
from .gravity_control import GravityControl


DEFAULT_TOPICS = dict(raw='/kl6e/wrench_raw', aligned='/kl6e/wrench_aligned',
                      compensated='/kl6e/wrench_compensated',
                      zeroed='/kl6e/wrench_compensated_zeroed', filtered='/kl6e/wrench',
                      base='/kl6e/wrench_compensated_base')
COMPONENTS = ('Fx', 'Fy', 'Fz', 'Mx', 'My', 'Mz')
COLORS = ('#d1495b', '#258858', '#2779bd')


class MonitorNode(Node):
    def __init__(self, history, zero_node='/ft_wrench_software_zero', pipeline_node='/ft_force_pipeline',
                 gravity_node='/ft_gravity_compensator', gate_compensation=False, **kwargs):
        super().__init__('kl6e_force_monitor', **kwargs)
        self.history = history
        self.zero_control = ZeroControl(self, history, zero_node, pipeline_node)
        self.gravity_control = GravityControl(self, history, gravity_node)
        self.gate_compensation = gate_compensation
        self.subscriptions_ = [self.create_subscription(
            WrenchStamped, history.topics[key], lambda msg, k=key: self.on_wrench(k, msg),
            qos_profile_sensor_data) for key in history.topics]

    def on_wrench(self, key, msg):
        f, t = msg.wrench.force, msg.wrench.torque
        stamp = msg.header.stamp.sec*1_000_000_000+msg.header.stamp.nanosec
        if key == 'zeroed' and not self.zero_control.accepts_zero_stamp(stamp):
            return
        if (self.gate_compensation and key in ('compensated', 'base')
                and not self.gravity_control.accepts_stamp(stamp)):
            return
        self.history.ingest(key, Sample(
            stamp,
            self.get_clock().now().nanoseconds, time.monotonic(), msg.header.frame_id,
            (f.x, f.y, f.z, t.x, t.y, t.z)))

    def destroy_node(self):
        self.zero_control.close()
        self.gravity_control.close()
        return super().destroy_node()


class MonitorWindow(QtWidgets.QMainWindow):
    def __init__(self, history, output_dir, stale_sec=1., ros_now=time.time_ns, demo=False, zero_control=None,
                 *, sensor_frame, calibration_info=None, view='legacy', base_frame='base_link',
                 gravity_control=None, owns_recorder=True):
        super().__init__()
        self.history, self.stale_sec, self.ros_now = history, stale_sec, ros_now
        self.paused, self.force_draw, self.closing = False, True, False
        self.worker_error = ''
        self.zero_control = zero_control
        self.gravity_control = gravity_control
        self.view, self.base_frame = view, base_frame
        self.demo = demo
        self.display_frame = base_frame if view == 'base' else sensor_frame
        self.owns_recorder = owns_recorder
        self.sensor_frame = sensor_frame
        self.setWindowTitle('KL6E · '+self.display_frame+' · 六维力监视器'+(' · 模拟数据' if demo else ''))
        self.resize(1200, 980)
        root = QtWidgets.QWidget()
        self.setCentralWidget(root)
        layout = QtWidgets.QVBoxLayout(root)
        title = QtWidgets.QLabel(('重力补偿后 · '+base_frame if view == 'base' else '六维力传感器 · 实时监视')
                                +('  【模拟数据】' if demo else ''))
        title.setStyleSheet('font-size:22px; font-weight:600; color:#20394d;')
        layout.addWidget(title)
        self.calibration_label = QtWidgets.QLabel()
        self.calibration_label.setTextFormat(QtCore.Qt.PlainText)
        self.calibration_label.setWordWrap(True)
        self.calibration_quality_label = QtWidgets.QLabel()
        self.calibration_quality_label.setWordWrap(True)
        if calibration_info:
            info = calibration_info
            center = ', '.join(f'{v:.3f}' for v in info['com_sensor_mm'])
            self.calibration_label.setText(
                f'标定：{info["created_at"]}  ·  质量 {info["mass_kg"]:.6f} kg  ·  '
                f'质心（测量轴，mm）[{center}]\n'
                f'参考系 {info["base_frame"]} → {sensor_frame}  ·  {Path(info["file"]).parent.name}')
            self.calibration_label.setToolTip(info['file'])
            metrics = info['metrics']
            quality = (f'拟合向量 RMSE：{metrics["force"]:.4f} N / {metrics["torque"]:.5f} N·m'
                       if metrics else info['report_note'] or '拟合误差报告未提供')
            quality += f'  ·  拟合轴向修正 {info["axis_rotation_deg"]:.2f}°（已用于补偿，界面不重复旋转）'
            quality += '  ·  '+('报告标记已验证' if info['online_use_ready'] else '待独立姿态验证')
            self.calibration_quality_label.setText(quality)
            self.calibration_quality_label.setStyleSheet(
                'padding:7px; background:#fff4dd; color:#80521b; border-radius:4px;')
        else:
            self.calibration_label.setText('本地模拟数据' if demo else '标定信息未提供')
            self.calibration_quality_label.hide()
        layout.addWidget(self.calibration_label)
        layout.addWidget(self.calibration_quality_label)
        controls = QtWidgets.QHBoxLayout()
        controls.addWidget(QtWidgets.QLabel('数据源'))
        self.mode = QtWidgets.QComboBox()
        choices = ([('原始读数（未滤波）', 'raw'), ('原始数据（已滤波）', 'filtered'),
                    ('重力补偿后 · '+sensor_frame, 'compensated'),
                    ('重力补偿后 · '+base_frame, 'base')] if view == 'sensor' else
                   [('重力补偿后 · '+base_frame, 'base')] if view == 'base' else
                   [('原始读数（未滤波）', 'raw'), ('重力补偿后', 'compensated'),
                    ('补偿前后对比', 'compare'), ('补偿后软件置零', 'zeroed'),
                    ('补偿前（低通滤波）', 'aligned')])
        for label, value in choices:
            self.mode.addItem(label, value)
        self.mode.currentIndexChanged.connect(self.redraw)
        controls.addWidget(self.mode)
        controls.addWidget(QtWidgets.QLabel('时间窗口'))
        self.window_sec = QtWidgets.QComboBox()
        for seconds in (10, 30, 60):
            self.window_sec.addItem(f'{seconds} 秒', seconds)
        self.window_sec.setCurrentIndex(1)
        self.window_sec.currentIndexChanged.connect(self.redraw)
        controls.addWidget(self.window_sec)
        self.pause_button = QtWidgets.QPushButton('暂停曲线')
        self.pause_button.clicked.connect(self.toggle_pause)
        controls.addWidget(self.pause_button)
        clear_button = QtWidgets.QPushButton('清空曲线')
        clear_button.clicked.connect(self.clear_history)
        controls.addWidget(clear_button)
        controls.addStretch()
        layout.addLayout(controls)
        zero_row = QtWidgets.QHBoxLayout()
        self.zero_toggle_button = QtWidgets.QPushButton('启用软件置零')
        self.zero_toggle_button.clicked.connect(self.toggle_zero)
        zero_row.addWidget(self.zero_toggle_button)
        self.zero_restart_button = QtWidgets.QPushButton('重新置零')
        self.zero_restart_button.clicked.connect(self.restart_zero)
        zero_row.addWidget(self.zero_restart_button)
        self.zero_state_label = QtWidgets.QLabel('软件置零：等待服务')
        self.zero_state_label.setWordWrap(True)
        zero_row.addWidget(self.zero_state_label, stretch=1)
        layout.addLayout(zero_row)
        if view != 'legacy':
            for widget in (self.zero_toggle_button, self.zero_restart_button, self.zero_state_label):
                widget.hide()
        gravity_row = QtWidgets.QHBoxLayout()
        self.gravity_button = QtWidgets.QPushButton('建立重力参考（停稳、无接触）')
        self.gravity_button.setToolTip('已硬件置零后，保持完整负载静止至少 5 秒再点击。仅更新重力模型零偏，不写传感器硬件零点。')
        self.gravity_button.clicked.connect(self.capture_gravity_reference)
        gravity_row.addWidget(self.gravity_button)
        self.gravity_state_label = QtWidgets.QLabel()
        self.gravity_state_label.setWordWrap(True)
        gravity_row.addWidget(self.gravity_state_label, stretch=1)
        layout.addLayout(gravity_row)
        if view == 'legacy':
            self.gravity_button.hide(); self.gravity_state_label.hide()
        elif view == 'base':
            self.gravity_button.hide()
        self.pipeline_label = QtWidgets.QLabel()
        self.pipeline_label.setWordWrap(True)
        layout.addWidget(self.pipeline_label)
        self.source_label = QtWidgets.QLabel()
        self.source_label.setWordWrap(True)
        layout.addWidget(self.source_label)
        self.state_label = QtWidgets.QLabel('等待数据')
        self.state_label.setWordWrap(True)
        layout.addWidget(self.state_label)

        cards = QtWidgets.QGridLayout()
        self.numbers = []
        for i, name in enumerate(COMPONENTS):
            label = QtWidgets.QLabel(f'{name}  —  {"N" if i < 3 else "N·m"}')
            label.setStyleSheet('font-size:23px; padding:8px; background:#f0f4f7; border-radius:5px;')
            cards.addWidget(label, i//3, i % 3)
            self.numbers.append(label)
        layout.addLayout(cards)
        self.norm_label = QtWidgets.QLabel('合力：— N    合力矩：— N·m')
        layout.addWidget(self.norm_label)

        self.figure = Figure(figsize=(10, 4.6), constrained_layout=True)
        self.canvas = FigureCanvasQTAgg(self.figure)
        self.axes = self.figure.subplots(2, 1, sharex=True)
        self.axes[0].set_ylabel('Force (N)')
        self.axes[1].set_ylabel('Torque (N m)')
        self.axes[1].set_xlabel('Time relative to now (s)')
        self.lines = {}
        self.plot_signature = None
        self.plot_background = None
        self.last_rescale = 0.
        for axis in self.axes:
            axis.grid(True, alpha=.25)
        for key in SOURCES:
            for i, name in enumerate(COMPONENTS):
                line, = self.axes[i//3].plot([], [], color=COLORS[i % 3],
                                           linestyle='--' if key == 'aligned' else '-',
                                           linewidth=1.2, label=f'{name} {key}', animated=True)
                self.lines[key, i] = line
        self.canvas.mpl_connect('draw_event', self.capture_plot_background)
        layout.addWidget(self.canvas, stretch=1)
        visible = QtWidgets.QHBoxLayout()
        visible.addWidget(QtWidgets.QLabel('显示分量'))
        self.checks = []
        for name in COMPONENTS:
            check = QtWidgets.QCheckBox(name)
            check.setChecked(True)
            check.toggled.connect(self.redraw)
            visible.addWidget(check)
            self.checks.append(check)
        visible.addStretch()
        layout.addLayout(visible)

        self.stats_label = QtWidgets.QLabel()
        self.stats = QtWidgets.QTableWidget(2, 6)
        self.stats.setHorizontalHeaderLabels(['Fx (N)', 'Fy (N)', 'Fz (N)', 'Mx (N·m)', 'My (N·m)', 'Mz (N·m)'])
        self.stats.setVerticalHeaderLabels(['均值', '标准差'])
        self.stats.horizontalHeader().setSectionResizeMode(QtWidgets.QHeaderView.Stretch)
        self.stats.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers)
        self.stats.setMaximumHeight(106)
        layout.addWidget(self.stats_label)
        layout.addWidget(self.stats)

        recording = QtWidgets.QHBoxLayout()
        recording.addWidget(QtWidgets.QLabel('CSV 目录'))
        self.output_dir = QtWidgets.QLineEdit(str(Path(output_dir).expanduser().resolve()))
        recording.addWidget(self.output_dir)
        self.browse_button = QtWidgets.QPushButton('选择目录')
        self.browse_button.clicked.connect(self.choose_directory)
        recording.addWidget(self.browse_button)
        self.record_button = QtWidgets.QPushButton('开始记录')
        self.record_button.clicked.connect(self.toggle_record)
        recording.addWidget(self.record_button)
        layout.addLayout(recording)
        self.record_label = QtWidgets.QLabel('原始/滤波数据保持测量轴；补偿数据按 TF 轴；base 数据仅旋转轴向，力矩仍在传感器原点。')
        self.record_label.setWordWrap(True)
        layout.addWidget(self.record_label)
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(100)  # Bounded 10 Hz redraw; no per-message GUI signals.
        self.refresh()

    def redraw(self, *_):
        self.force_draw = True

    def capture_gravity_reference(self):
        if self.gravity_control is not None:
            self.gravity_control.request_reference()
            self.refresh_gravity_controls()

    def refresh_gravity_controls(self):
        if self.view == 'legacy':
            return
        if self.gravity_control is None:
            self.gravity_button.setEnabled(False)
            self.gravity_state_label.setText('本地模拟：硬件置零后的姿态重力变化补偿')
            return
        info = self.gravity_control.snapshot()
        state = info['state']
        self.gravity_button.setEnabled(info['available'] and not info['busy'])
        ready = info.get('reference_usable', state.get('reference_ready', False)
                         and state.get('bias_revision', 0) > 0)
        text = ('重力参考已建立' if ready else '等待建立当前无接触重力参考')
        if not info['available']:
            text = '重力参考服务不可用'
        if info['busy']:
            text = '正在建立参考，请保持停稳、无接触'
        self.gravity_state_label.setText(text+f' · 版本 {state.get("bias_revision", 0)} · '+info['message'])
        self.gravity_state_label.setStyleSheet('color:#237a4d;' if ready else 'color:#b55426;')

    def toggle_zero(self):
        if self.zero_control is not None:
            state = self.zero_control.snapshot()['state']
            self.zero_control.request('enable', not state.get('enabled', False))
            self.refresh_zero_controls()

    def restart_zero(self):
        if self.zero_control is not None:
            self.zero_control.request('restart')
            self.refresh_zero_controls()

    def refresh_zero_controls(self):
        if self.zero_control is None:
            self.zero_toggle_button.setEnabled(False)
            self.zero_restart_button.setEnabled(False)
            self.zero_state_label.setText('软件置零控制不可用'+('（本地模拟）' if '模拟' in self.windowTitle() else ''))
            return
        info = self.zero_control.snapshot()
        state = info['state']
        enabled = state.get('enabled', False)
        self.zero_toggle_button.setText('关闭软件置零' if enabled else '启用软件置零')
        can_control = info['available'] and not info['busy']
        self.zero_toggle_button.setEnabled(can_control)
        self.zero_restart_button.setEnabled(can_control)
        phases = dict(disabled='已关闭', waiting='等待有效数据', warmup='预热',
                      averaging='采集均值', unstable='等待稳定', ready='已就绪', error='异常')
        phase = state.get('phase', '')
        text = phases.get(phase, '等待服务') if info['available'] else '服务不可用，当前状态未确认'
        if phase == 'ready' and state.get('input_fresh') is False:
            text += '，输入数据已超时'
        if info['busy']:
            text += '，请求处理中'
        text += f'；样本 {state.get("sample_count", 0)}；{info["message"]}'
        if state.get('error'):
            text += '；'+state['error']
        self.zero_state_label.setText('软件置零：'+text)
        pipeline = info['pipeline']
        self.pipeline_label.setText('统一链路：'+pipeline.get('phase', '')+' · '+pipeline.get('message', '')
                                    if pipeline else '')
        if phase == 'disabled' and self.mode.currentData() == 'zeroed':
            self.mode.setCurrentIndex(self.mode.findData('compensated'))

    def toggle_pause(self):
        self.paused = not self.paused
        self.pause_button.setText('恢复曲线' if self.paused else '暂停曲线')

    def clear_history(self):
        self.history.clear()
        self.force_draw = True

    def choose_directory(self):
        directory = QtWidgets.QFileDialog.getExistingDirectory(self, 'CSV 保存目录', self.output_dir.text())
        if directory:
            self.output_dir.setText(directory)

    def toggle_record(self):
        recorder = self.history.recorder
        if recorder.status()['active']:
            recorder.stop()
        else:
            try:
                recorder.start(self.output_dir.text())
            except (ValueError, OSError) as exc:
                QtWidgets.QMessageBox.critical(self, '无法开始记录', str(exc))
        self.refresh_recording()

    def refresh_recording(self):
        state = self.history.recorder.status()
        self.record_button.setEnabled(not state['busy'] or state['active'])
        self.record_button.setText('停止记录' if state['active'] else ('正在保存…' if state['busy'] else '开始记录'))
        self.output_dir.setEnabled(not state['busy'])
        self.browse_button.setEnabled(not state['busy'])
        if state['path']:
            phase = '记录中' if state['active'] else ('正在结束记录' if state['busy'] else '记录已结束')
            text = f'{phase} · 已写 {state["written"]} 条 · 队列溢出丢弃 {state["dropped"]} 条\n{state["path"]}'
            if state['error']:
                text += '\n写盘错误：'+state['error']
            self.record_label.setText(text)
            self.record_label.setStyleSheet('color:#bb263b;' if state['error'] or state['dropped'] else '')
        if self.closing and not state['busy']:
            self.close()

    def source_state(self, key, sample, valid, rows, invalid, now, ros_now):
        if sample is None:
            return f'{key}：等待有效数据（无效 {invalid} 条）', False
        age = now-sample.received_mono
        stamp_age = (ros_now-sample.stamp_ns)/1e9
        rate = receive_rate(rows, now)
        rate_text = f'{rate:.1f} Hz' if rate is not None and age <= self.stale_sec else '— Hz'
        if not valid:
            state = '最新输入无效，显示上次有效值'
        elif age > self.stale_sec:
            state = '数据超时，旧值已过期'
        elif stamp_age > self.stale_sec or stamp_age < -.05:
            state = '消息时间戳过期或超前'
        else:
            state = '正常接收'
        return (f'{key}：{state} · {rate_text} · 接收间隔 {age:.2f}s · '
                f'消息年龄 {stamp_age:.3f}s · 无效 {invalid} 条',
                valid and age <= self.stale_sec and -.05 <= stamp_age <= self.stale_sec)

    def refresh(self):
        self.refresh_zero_controls()
        self.refresh_gravity_controls()
        now, ros_now = time.monotonic(), self.ros_now()
        seconds = self.window_sec.currentData()
        rows, latest, valid, invalid = self.history.snapshot(now, seconds)
        mode = self.mode.currentData()
        key = 'compensated' if mode == 'compare' else mode
        self.display_frame = self.base_frame if key == 'base' else self.sensor_frame
        self.setWindowTitle('KL6E · '+self.display_frame+' · 六维力监视器'
                            +(' · 模拟数据' if self.demo else ''))
        selected = ('aligned', 'compensated') if mode == 'compare' else (key,)
        axes = ('传感器本体测量轴（未追加旋转）' if key in ('raw', 'filtered') else
                self.base_frame+'（力矩参考点：传感器原点）' if key == 'base' else
                self.sensor_frame+'（当前 TF 轴，未追加旋转）')
        self.source_label.setText('话题：'+'  |  '.join(self.history.topics[k] for k in selected)
                                  +'\n显示坐标系：'+axes+'；输入消息 frame_id：'
                                  +(latest[key].frame_id if latest[key] else '—')
                                  +'；CSV 保留输入轴向')
        descriptions, healthy = [], True
        for source in selected:
            description, ok = self.source_state(source, latest[source], valid[source], rows[source],
                                                invalid[source], now, ros_now)
            descriptions.append(description)
            healthy = healthy and ok
            if (latest[source] is not None
                    and latest[source].frame_id != self.display_frame):
                descriptions.append(f'{source}：输入 frame 与显示坐标系 {self.display_frame} 不符，无法显示')
                healthy = False
        if self.worker_error:
            descriptions.append('ROS 接收线程已停止：'+self.worker_error)
            healthy = False
        # Compensator outputs are already in the current TF sensor frame.
        # Applying the former display rotation here would rotate them twice.
        for source in selected:
            rows[source] = self.display_samples(rows[source])
            converted = self.display_samples([latest[source]]) if latest[source] else []
            latest[source] = converted[0] if converted else None
        view_rows = rows[key]
        if mode == 'compare':
            first, second = paired(rows['aligned'], rows['compensated'])
            plots = {'aligned': first, 'compensated': second}
            view_rows = second
            descriptions.append(f'同时间戳、同坐标系匹配 {len(second)} 对；数值卡显示补偿后最新值')
            if not second:
                healthy = False
        else:
            plots = {key: rows[key]}
        self.state_label.setText('\n'.join(descriptions))
        self.state_label.setStyleSheet('color:#237a4d;' if healthy else 'color:#b55426;')
        sample = latest[key]
        for i, label in enumerate(self.numbers):
            unit, digits = ('N', 3) if i < 3 else ('N·m', 5)
            text = f'{sample.values[i]:.{digits}f}' if sample else '—'
            label.setText(f'{COMPONENTS[i]}  {text}  {unit}')
            label.setStyleSheet('font-size:23px; padding:8px; background:#f0f4f7; border-radius:5px; '
                               +('color:#20394d;' if healthy else 'color:#7e8992;'))
        if sample:
            f, t = np.linalg.norm(sample.values[:3]), np.linalg.norm(sample.values[3:])
            self.norm_label.setText(f'合力 |F|：{f:.3f} N    合力矩 |M|：{t:.5f} N·m'
                                    +('    【旧值/无效状态，请查看数据状态】' if not healthy else ''))
        else:
            self.norm_label.setText('合力 |F|：— N    合力矩 |M|：— N·m')
        info = statistics(view_rows)
        for row, name in enumerate(('mean', 'std')):
            for col in range(6):
                value = info[name][col] if info else float('nan')
                text = f'{value:.{3 if col < 3 else 5}f}' if math.isfinite(value) else '—'
                self.stats.setItem(row, col, QtWidgets.QTableWidgetItem(text))
        stat_text = f'最近 {seconds} 秒统计 · {"补偿后匹配样本" if mode == "compare" else self.mode.currentText()}'
        if info:
            stat_text += f' · n={info["count"]} · 向量 RMS：{info["force_rms"]:.3f} N / {info["torque_rms"]:.5f} N·m'
        else:
            stat_text += ' · 暂无数据'
        self.stats_label.setText(stat_text)
        if not self.paused or self.force_draw:
            self.draw_plots(plots, now, seconds)
            self.force_draw = False
        self.refresh_recording()

    def display_samples(self, samples):
        return [sample for sample in samples if sample.frame_id == self.display_frame]

    def draw_plots(self, plots, now, seconds):
        for (key, i), line in self.lines.items():
            samples = plots.get(key, [])
            show = key in plots and self.checks[i].isChecked()
            line.set_visible(show)
            # Limit painted points while statistics/CSV retain every received sample.
            if samples and show:
                step = max(1, math.ceil(len(samples)/2000))
                drawn = samples[::step]
                line.set_data([s.received_mono-now for s in drawn], [s.values[i] for s in drawn])
            else:
                line.set_data([], [])
        signature = (seconds, tuple(k for k, line in self.lines.items() if line.get_visible()))
        changed = signature != self.plot_signature
        rescale = False
        for i, axis in enumerate(self.axes):
            visible = [line for line in axis.lines if line.get_visible()]
            if changed:
                axis.set_xlim(-seconds, 0)
                old = axis.get_legend()
                if old:
                    old.remove()
                if visible:
                    legend = axis.legend(visible, [line.get_label() for line in visible],
                                         loc='upper left', ncol=3, fontsize=8, framealpha=1.)
                    legend.set_animated(True)
            values = [np.asarray(line.get_ydata()) for line in visible if len(line.get_ydata())]
            if values:
                low = min(float(y.min()) for y in values)
                high = max(float(y.max()) for y in values)
                span = max(high-low, .1 if i == 0 else .01)
                lower, upper = axis.get_ylim()
                shrink = now-self.last_rescale > 2. and span < (upper-lower)*.45
                if changed or low < lower or high > upper or shrink:
                    axis.set_ylim(low-.15*span, high+.15*span)
                    rescale = True
        self.plot_signature = signature
        if changed or rescale or self.plot_background is None:
            self.last_rescale = now
            self.canvas.draw()
        else:
            # Reuse the axes/tick layout; repaint only the moving lines.
            self.canvas.restore_region(self.plot_background)
            self.paint_plot_lines()
            self.canvas.blit(self.figure.bbox)

    def capture_plot_background(self, _event):
        # Also runs after a window resize, so cached pixels always match its size.
        self.plot_background = self.canvas.copy_from_bbox(self.figure.bbox)
        self.paint_plot_lines()

    def paint_plot_lines(self):
        for axis in self.axes:
            for line in axis.lines:
                if line.get_visible():
                    axis.draw_artist(line)
            legend = axis.get_legend()
            if legend is not None:
                axis.draw_artist(legend)

    def closeEvent(self, event):
        if not self.owns_recorder:
            self.timer.stop()
            event.accept()
            return
        self.history.recorder.stop()
        if self.history.recorder.status()['busy']:
            self.closing = True
            self.record_label.setText('正在保存剩余 CSV 数据，完成后关闭…')
            event.ignore()
        else:
            self.timer.stop()
            event.accept()


class DemoFeed:
    """Local-only demo: does not initialize ROS or publish into the robot graph."""

    def __init__(self, history):
        self.history = history
        self.start = time.monotonic()

    def tick(self):
        mono, stamp = time.monotonic(), time.time_ns()
        phase = mono-self.start
        compensated = np.array([.12*np.sin(phase), .08*np.cos(phase), .05*np.sin(2*phase),
                                .003*np.sin(phase), .004*np.cos(phase), .002*np.sin(2*phase)])
        aligned = compensated+np.array([.3, -.2, -7.2, .03, .6, -.02])
        raw = aligned.copy()  # Demo measurement and current TF axes coincide.
        base_R = np.array([[0., -1., 0.], [1., 0., 0.], [0., 0., 1.]])
        base = np.r_[base_R @ compensated[:3], base_R @ compensated[3:]]
        for key, values in dict(raw=raw, aligned=aligned, filtered=aligned,
                                compensated=compensated, zeroed=compensated, base=base).items():
            frame = 'base_link' if key == 'base' else 'demo_sensor_frame'
            self.history.ingest(key, Sample(stamp, stamp, mono, frame, tuple(values)))


def main(args=None):
    argv = sys.argv if args is None else ['kl6e_force_monitor', *args]
    parser = argparse.ArgumentParser(description=__doc__)
    for key in SOURCES:
        parser.add_argument('--'+key+'-topic', default=DEFAULT_TOPICS[key])
    parser.add_argument('--output-dir', default='ft_monitor_data')
    parser.add_argument('--stale-sec', type=float, default=1.)
    parser.add_argument('--demo', action='store_true', help='local 50 Hz simulated input; no ROS/hardware access')
    parser.add_argument('--zero-node', default='/ft_wrench_software_zero')
    parser.add_argument('--pipeline-node', default='/ft_force_pipeline')
    parser.add_argument('--gravity-node', default='/ft_gravity_compensator')
    parser.add_argument('--calibration-file', help='defaults to the installed force pipeline calibration')
    parser.add_argument('--fit-variant', default='auto')
    options = parser.parse_args(remove_ros_args(argv)[1:])
    if not math.isfinite(options.stale_sec) or options.stale_sec <= 0:
        parser.error('--stale-sec must be positive and finite')
    topics = {key: getattr(options, key+'_topic') for key in SOURCES}
    if any(not value.strip() for value in topics.values()) or len(set(topics.values())) != len(SOURCES):
        parser.error('all input topics must be nonempty and distinct')
    if options.demo:
        sensor_frame, calibration_info = 'demo_sensor_frame', None
    else:
        calibration_file, fit_variant = options.calibration_file, options.fit_variant
        if not calibration_file:
            from ament_index_python.packages import get_package_share_directory
            from .pipeline_config import load_profile
            profile = load_profile(Path(get_package_share_directory('kl6e_force_sensor'))
                                   / 'config/force_pipeline.yaml')
            calibration_file = profile['gravity']['calibration_file']
            fit_variant = profile['gravity']['fit_variant']
        sensor_frame, calibration_info = load_monitor_context(calibration_file, fit_variant)
    history = WrenchHistory(topics)
    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([argv[0]])
    app.setStyle('Fusion')
    node = executor = worker = None
    try:
        if not options.demo:
            rclpy.init(args=argv)
            node = MonitorNode(history, options.zero_node, options.pipeline_node,
                               options.gravity_node, gate_compensation=True)
            executor = SingleThreadedExecutor()
            executor.add_node(node)
        base_frame = calibration_info['base_frame'] if calibration_info else 'base_link'
        window = MonitorWindow(history, options.output_dir, options.stale_sec,
                               (lambda: node.get_clock().now().nanoseconds) if node else time.time_ns,
                               demo=options.demo, zero_control=node.zero_control if node else None,
                               sensor_frame=sensor_frame, calibration_info=calibration_info,
                               view='sensor', base_frame=base_frame,
                               gravity_control=node.gravity_control if node else None)
        if options.demo:
            feed = DemoFeed(history)
            timer = QtCore.QTimer(window)
            timer.timeout.connect(feed.tick)
            timer.start(20)
        else:
            def spin():
                try:
                    executor.spin()
                except ExternalShutdownException:
                    window.worker_error = 'ROS context 已关闭'
                except Exception as exc:
                    window.worker_error = str(exc)
            worker = threading.Thread(target=spin, daemon=True)
            worker.start()
        signal.signal(signal.SIGINT, lambda *_: window.close())
        window.show()
        app.exec_()
    finally:
        if executor is not None:
            executor.shutdown(timeout_sec=2.)
        if worker is not None:
            worker.join(timeout=2.)
        if node is not None:
            node.destroy_node()
        if not options.demo and rclpy.ok():
            rclpy.shutdown()
        if not history.recorder.close():
            print('CSV 写盘线程未及时结束，请检查磁盘状态。', file=sys.stderr)


if __name__ == '__main__':
    main()
