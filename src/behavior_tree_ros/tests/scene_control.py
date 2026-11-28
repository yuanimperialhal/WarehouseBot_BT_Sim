#!/usr/bin/env python3
"""Local teaching controls: run the learner binary and change simulated battery."""
import queue
import signal
import subprocess
import tempfile
import threading
import time
from pathlib import Path
import tkinter as tk
from tkinter import ttk, font as tkfont

import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.executors import ExternalShutdownException
from ament_index_python.packages import get_package_prefix
from lifecycle_msgs.srv import GetState
from rcl_interfaces.msg import Parameter, ParameterValue, ParameterType
from rcl_interfaces.srv import SetParameters
from nav_msgs.msg import Odometry
from std_srvs.srv import Trigger


def display_font(family, line_height, weight='normal'):
    # Xft and Tk may apply different DPI scaling; use measured glyph height.
    probe = tkfont.Font(family=family, size=-line_height, weight=weight)
    size = max(1, round(line_height * line_height / probe.metrics('linespace')))
    return (family, -size, weight)


class SceneControl(Node):
    def __init__(self, window):
        super().__init__('bt_scene_control')
        self.window = window
        self.proc = None
        self.terminal = False
        self.pending = False
        self.request_generation = 0
        self.shutdown_requested = False
        self.closing = False
        self.ready = False
        self.odom_received = False
        self.events = queue.Queue()
        self.state_query = None
        self.next_check = 0.0
        self.run_number = 0
        self.last_feedback_display = 0.0
        self.log_dir = Path(tempfile.mkdtemp(prefix='bt-scene-runs-'))
        self.binary = str(Path(get_package_prefix('behavior_tree_ros')) / 'lib/behavior_tree_ros/ros_tree')
        self.battery_client = self.create_client(SetParameters, '/mock_station/set_parameters')
        self.lifecycle = self.create_client(GetState, '/bt_navigator/get_state')
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.build_window()
        for name, action in [('start_delivery', lambda: self.start_task(1.5, -0.55, '去仓库')),
                             ('return_home', lambda: self.start_task(-2.0, -0.5, '返回起点')),
                             ('low_battery', lambda: self.set_battery(10.0)),
                             ('restore_battery', lambda: self.set_battery(80.0)),
                             ('cancel_task', self.cancel_task)]:
            self.create_service(Trigger, '~/' + name, self.service_callback(action))
        self.window.protocol('WM_DELETE_WINDOW', self.close_window)
        self.window.after(50, self.pump)
        self.append('场景：检查电量 → 检查站点 → 发送导航 → 到达 / 中途取消。')
        self.append('先等导航就绪，再点“① 去仓库”。机器人移动时可点“② 电量降到10%”。')
        self.append('完整运行日志：' + str(self.log_dir))

    def build_window(self):
        self.window.title('行为树 × Nav2｜仓库配送实验')
        self.window.tk.call('tk', 'scaling', 1.3)
        ttk.Style(self.window).configure('.', font=display_font('Sans', 22))
        self.window.geometry('800x900+1550+100')
        self.window.configure(bg='#eef2f6')
        frame = ttk.Frame(self.window, padding=18)
        frame.pack(fill='both', expand=True)
        ttk.Label(frame, text='你写的代码，正在控制这辆机器人', font=display_font('Sans', 32, 'bold')).pack(anchor='w')
        ttk.Label(frame, text='RViz：机器人与路线　｜　下方色块：行为节点日志状态').pack(anchor='w', pady=8)
        self.status = tk.StringVar(value='正在启动地图、定位和导航，请稍候…')
        ttk.Label(frame, textvariable=self.status, wraplength=675, font=display_font('Sans', 25)).pack(anchor='w', pady=10)
        self.buttons = []
        for text, callback in [('① 去仓库（自动恢复80%电量）', lambda: self.start_task(1.5, -0.55, '去仓库')),
                               ('② 电量降到10%：观察中断', lambda: self.set_battery(10.0)),
                               ('③ 返回起点（自动恢复80%电量）', lambda: self.start_task(-2.0, -0.5, '返回起点')),
                               ('恢复80%电量', lambda: self.set_battery(80.0)),
                               ('取消当前任务', self.cancel_task)]:
            button = ttk.Button(frame, text=text, command=callback)
            button.pack(fill='x', pady=4)
            self.buttons.append(button)
        ttk.Label(frame, text='黄 = RUNNING　绿 = SUCCESS　红 = FAILURE　橙 = HALTED', wraplength=740).pack(anchor='w', pady=10)
        ttk.Label(frame, text='这些按钮启动的是你的 ros_tree；Nav2 负责规划路线和控制移动。', wraplength=675).pack(anchor='w')
        self.output = tk.Text(frame, height=20, wrap='word', font=display_font('Monospace', 21), bg='#101b2a', fg='#d9e6f3')
        self.output.pack(fill='both', expand=True, pady=10)
        self.output.configure(state='disabled')

    def append(self, text):
        self.output.configure(state='normal')
        self.output.insert('end', text + '\n')
        self.output.see('end')
        if int(self.output.index('end-1c').split('.')[0]) > 250:
            self.output.delete('1.0', '50.0')
        self.output.configure(state='disabled')

    def on_odom(self, _):
        self.odom_received = True

    def service_callback(self, action):
        def callback(_, response):
            response.success = bool(action())
            response.message = 'request accepted' if response.success else 'not ready or task still running'
            return response
        return callback

    def set_battery(self, value, then=None):
        if not self.battery_client.service_is_ready():
            self.append('电量模拟服务尚未就绪。')
            return False
        request = SetParameters.Request(parameters=[Parameter(name='battery_percent', value=ParameterValue(
            type=ParameterType.PARAMETER_DOUBLE, double_value=value))])
        generation = self.request_generation
        future = self.battery_client.call_async(request)
        def done(result):
            try:
                accepted = all(item.successful for item in result.result().results)
                if not accepted:
                    raise RuntimeError('parameter update rejected')
                self.append(f'模拟电量已设为 {value:.0f}%。下一次电量检查会读取它。')
                if then:
                    then()
            except Exception as exc:
                if then is not None and generation == self.request_generation:
                    self.pending = False
                self.append('电量设置失败：' + str(exc))
        future.add_done_callback(done)
        return True

    def start_task(self, x, y, label):
        if self.closing or self.pending or not self.ready:
            self.append('请等导航就绪、前一个请求处理完毕。')
            return False
        if self.proc and self.proc.poll() is None:
            if not self.terminal:
                self.append('任务仍在执行。可调低电量或取消，等任务结束后再发新任务。')
                return False
            self.pending = True
            self.request_generation += 1
            self.proc.send_signal(signal.SIGINT)
            self.after_previous_exit(x, y, label, time.monotonic() + 5.0, self.request_generation)
            return True
        if self.proc and self.proc.returncode != 0:
            self.append('上个任务退出异常；请检查日志并重新启动演示，避免重叠导航。')
            return False
        self.pending = True
        self.request_generation += 1
        generation = self.request_generation
        if not self.set_battery(80.0, lambda: self.spawn_runner(x, y, label, generation)):
            self.pending = False
            return False
        return True

    def after_previous_exit(self, x, y, label, deadline, generation):
        if self.closing or generation != self.request_generation:
            return
        code = self.proc.poll()
        if code is None:
            if time.monotonic() >= deadline:
                self.pending = False
                self.append('旧任务尚未确认退出，未启动新任务。')
                return
            self.window.after(50, lambda: self.after_previous_exit(x, y, label, deadline, generation))
            return
        self.pending = False
        if code != 0:
            self.append('旧任务未确认结束，未启动新任务。')
            return
        self.start_task(x, y, label)

    def spawn_runner(self, x, y, label, generation):
        if self.closing or generation != self.request_generation:
            return
        self.pending = False
        self.run_number += 1
        self.terminal = False
        path = self.log_dir / f'run_{self.run_number:02d}.log'
        args = [self.binary, '--ros-args', '-p', 'navigation_action:=/navigate_to_pose',
                '-p', 'use_sim_time:=true', '-p', f'goal_x:={x}', '-p', f'goal_y:={y}',
                '-p', 'navigation_timeout:=75']
        try:
            self.proc = subprocess.Popen(args, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                         text=True, bufsize=1, start_new_session=True)
        except OSError as exc:
            self.append('无法启动 ros_tree：' + str(exc))
            return
        self.status.set(f'{label}：目标 ({x}, {y})，查看 RViz 中的路线和节点颜色。')
        self.append(f'--- 第{self.run_number}次：{label}；日志 {path.name} ---')
        threading.Thread(target=self.read_output, args=(self.proc, path), daemon=True).start()

    def read_output(self, process, path):
        with path.open('w') as log:
            for line in process.stdout:
                log.write(line)
                log.flush()
                self.events.put(line.strip())
        process.stdout.close()

    def cancel_task(self):
        had_pending = self.pending
        self.pending = False
        self.request_generation += 1
        if had_pending:
            self.append("已撤销尚未启动的新任务。")
        if self.proc and self.proc.poll() is None:
            self.proc.send_signal(signal.SIGINT)
            self.append('已通知行为树退出，等待它取消导航并收取最终结果。')
            return True
        if not had_pending:
            self.append('当前没有正在运行的行为树进程。')
        return had_pending

    def close_window(self):
        self.closing = True
        if self.proc and self.proc.poll() is None:
            self.cancel_task()
            self.status.set('正在取消任务并等待退出…')
            self.wait_close()
        else:
            self.window.destroy()

    def wait_close(self):
        if self.proc.poll() is None:
            self.window.after(100, self.wait_close)
        else:
            self.window.destroy()

    def pump(self):
        try:
            self.pump_once()
        except (KeyboardInterrupt, ExternalShutdownException):
            self.window.destroy()

    def pump_once(self):
        if self.shutdown_requested and not self.closing:
            self.close_window()
            if not self.window.winfo_exists():
                return
        if not rclpy.ok():
            self.window.destroy()
            return
        for _ in range(8):
            rclpy.spin_once(self, timeout_sec=0)
        while not self.events.empty():
            line = self.events.get_nowait()
            if 'Tree finished;' in line:
                self.terminal = True
            if 'Tree status: SUCCESS' in line:
                self.status.set('任务成功：已到达目标。可以开始下一次任务。')
            elif 'Tree status: FAILURE' in line:
                self.status.set('任务失败 / 中断：查看电量和导航节点；确认最终取消结果。')
            if 'Move: distance remaining' in line:
                if time.monotonic() - self.last_feedback_display < 1.0:
                    continue
                self.last_feedback_display = time.monotonic()
            if 'Tree status: RUNNING' not in line and 'Battery: 80.0% -> OK' not in line:
                self.append(line)
        now = time.monotonic()
        if now >= self.next_check and not self.state_query and self.lifecycle.service_is_ready():
            self.state_query = self.lifecycle.call_async(GetState.Request())
            self.next_check = now + 1.0
        if self.state_query and self.state_query.done():
            try:
                self.ready = self.state_query.result().current_state.id == 3 and self.odom_received and self.battery_client.service_is_ready()
                if self.ready and self.run_number == 0:
                    self.status.set('导航已就绪：点击“① 去仓库”，观察地图中的机器人。')
            except Exception:
                self.ready = False
            self.state_query = None
        self.window.after(50, self.pump)


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    window = tk.Tk()
    node = SceneControl(window)
    def request_shutdown(signum, frame):
        node.shutdown_requested = True
    signal.signal(signal.SIGINT, request_shutdown)
    signal.signal(signal.SIGTERM, request_shutdown)
    try:
        window.mainloop()
    except KeyboardInterrupt:
        pass
    finally:
        if node.proc and node.proc.poll() is None:
            node.proc.send_signal(signal.SIGINT)
            try:
                node.proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                node.get_logger().error('Runner did not exit; task end NOT confirmed')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
