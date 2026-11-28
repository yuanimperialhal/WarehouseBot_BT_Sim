import importlib.util
import queue
import signal
import tempfile
import unittest
from concurrent.futures import Future
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

spec = importlib.util.spec_from_file_location('scene_control', str(Path(__file__).with_name('scene_control.py')))
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


class Window:
    def __init__(self):
        self.exists = True
        self.callbacks = []
    def after(self, delay, callback):
        self.callbacks.append(callback)
    def destroy(self):
        self.exists = False
    def winfo_exists(self):
        return self.exists


class Battery:
    def __init__(self):
        self.futures = []
    def service_is_ready(self):
        return True
    def call_async(self, request):
        future = Future()
        self.futures.append(future)
        return future
    def finish(self, index, accepted=True):
        self.futures[index].set_result(SimpleNamespace(results=[SimpleNamespace(successful=accepted)]))


class Process:
    def __init__(self):
        self.returncode = None
        self.signals = []
    def poll(self):
        return self.returncode
    def send_signal(self, value):
        self.signals.append(value)


def controller():
    obj = object.__new__(module.SceneControl)
    obj.window = Window()
    obj.proc = None
    obj.terminal = obj.pending = obj.shutdown_requested = obj.closing = False
    obj.ready = True
    obj.request_generation = obj.run_number = 0
    obj.events = queue.Queue()
    obj.state_query = None
    obj.next_check = float('inf')
    obj.last_feedback_display = 0.0
    obj.log_dir = Path(tempfile.gettempdir())
    obj.binary = '/fake/ros_tree'
    obj.battery_client = Battery()
    obj.append = Mock()
    obj.status = Mock()
    return obj


class ControlsTests(unittest.TestCase):
    def setUp(self):
        self.popen = patch.object(module.subprocess, 'Popen', side_effect=lambda *a, **kw: Process()).start()
        patch.object(module.threading, 'Thread').start()
        self.addCleanup(patch.stopall)

    def test_cancel_pending_then_late_reply_does_not_spawn(self):
        obj = controller()
        self.assertTrue(obj.start_task(1.5, -0.55, 'delivery'))
        self.assertTrue(obj.cancel_task())
        obj.battery_client.finish(0)
        self.popen.assert_not_called()
        self.assertFalse(obj.pending)

    def test_canceled_old_reply_does_not_consume_new_pending_request(self):
        obj = controller()
        obj.start_task(1.5, -0.55, 'delivery')
        obj.cancel_task()
        obj.start_task(-2.0, -0.5, 'home')
        obj.battery_client.finish(0)
        self.assertTrue(obj.pending)
        self.popen.assert_not_called()
        obj.battery_client.finish(1)
        self.popen.assert_called_once()
        self.assertIn('goal_x:=-2.0', self.popen.call_args.args[0])

    def test_cancel_while_waiting_previous_exit_cancels_replacement(self):
        obj = controller()
        obj.proc = Process()
        obj.terminal = True
        obj.start_task(1.5, -0.55, 'delivery')
        obj.cancel_task()
        obj.proc.returncode = 0
        obj.window.callbacks.pop(0)()
        self.assertEqual(obj.battery_client.futures, [])
        self.popen.assert_not_called()

    def test_close_before_parameter_response_does_not_spawn(self):
        obj = controller()
        obj.start_task(1.5, -0.55, 'delivery')
        obj.close_window()
        obj.battery_client.finish(0)
        self.popen.assert_not_called()
        self.assertFalse(obj.window.exists)

    def test_shutdown_flag_without_runner_destroys_window_before_spin(self):
        obj = controller()
        obj.shutdown_requested = True
        with patch.object(module.rclpy, 'spin_once') as spin:
            obj.pump_once()
            spin.assert_not_called()
        self.assertTrue(obj.closing)
        self.assertFalse(obj.window.exists)

    def test_shutdown_flag_with_runner_waits_and_signals_once(self):
        obj = controller()
        obj.proc = Process()
        obj.shutdown_requested = True
        with patch.object(module.rclpy, 'ok', return_value=True), patch.object(module.rclpy, 'spin_once'):
            obj.pump_once()
            obj.pump_once()
        self.assertEqual(obj.proc.signals, [signal.SIGINT])
        self.assertTrue(obj.window.exists)
        obj.proc.returncode = 0
        obj.wait_close()
        self.assertFalse(obj.window.exists)

    def test_stale_failed_reply_cannot_clear_new_pending_request(self):
        obj = controller()
        obj.start_task(1.5, -0.55, 'delivery')
        obj.cancel_task()
        obj.start_task(-2.0, -0.5, 'home')
        obj.battery_client.finish(0, accepted=False)
        self.assertTrue(obj.pending, 'Stale rejected parameter response cleared the new task pending flag')

    def test_main_uses_flag_handler_then_cleans_context(self):
        obj = controller()
        obj.destroy_node = Mock()
        handlers = {}
        def set_handler(sig, callback):
            handlers[sig] = callback
        def mainloop():
            handlers[signal.SIGTERM](signal.SIGTERM, None)
            self.assertTrue(obj.shutdown_requested)
            obj.pump_once()
        obj.window.mainloop = mainloop
        with patch.object(module.rclpy, 'init') as init, patch.object(module.rclpy, 'ok', return_value=True), \
                patch.object(module.rclpy, 'shutdown') as shutdown, patch.object(module.tk, 'Tk', return_value=obj.window), \
                patch.object(module, 'SceneControl', return_value=obj), patch.object(module.signal, 'signal', side_effect=set_handler):
            module.main()
            init.assert_called_once_with(signal_handler_options=module.SignalHandlerOptions.NO)
            obj.destroy_node.assert_called_once()
            shutdown.assert_called_once()
        self.assertIn(signal.SIGINT, handlers)
        self.assertIn(signal.SIGTERM, handlers)

    def test_manual_battery_failure_cannot_clear_pending_start(self):
        obj = controller()
        obj.start_task(1.5, -0.55, 'delivery')
        obj.set_battery(10.0)
        obj.battery_client.finish(1, accepted=False)
        self.assertTrue(obj.pending, 'Unrelated battery change cleared pending start')


if __name__ == '__main__':
    unittest.main(verbosity=2)
