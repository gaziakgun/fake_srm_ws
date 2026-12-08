"""Static and UI guards complement the actual DDS negative test."""
import ast
from pathlib import Path
import os
import pytest

ROOT = Path(__file__).parents[1]


def test_no_sim_runner_subprocess_or_production_ros_nodes():
    for name in ['backend.py', 'model.py', 'shadow.py', 'panel.py']:
        tree = ast.parse((ROOT/'vehicle_test_tools'/name).read_text())
        imports = [n.module or '' for n in ast.walk(tree) if isinstance(n, ast.ImportFrom)]
        imports += [a.name for n in ast.walk(tree) if isinstance(n, ast.Import) for a in n.names]
        assert not any(i.startswith(('subprocess', 'ev_test_tools', 'cuip_v2x_emergency_yield.emergency_yield_node',
            'cuip_v2x_emergency_yield.yield_supervisor', 'cuip_v2x_emergency_yield.autoware_adapter',
            'cuip_v2x_emergency_yield.routing_adapter')) for i in imports)
        calls = [n for n in ast.walk(tree) if isinstance(n, ast.Call)]
        assert not any(isinstance(n.func, ast.Attribute) and n.func.attr in ('system', 'kill', 'popen', 'killpg', 'execv') for n in calls)


def test_launch_has_no_vehicle_or_simulator_components():
    s = (ROOT/'launch/vehicle_test_generator.launch.py').read_text()
    tree = ast.parse(s)
    calls = [n for n in ast.walk(tree) if isinstance(n, ast.Call)]
    assert not any(isinstance(n.func, ast.Name) and n.func.id in ('Node', 'IncludeLaunchDescription') for n in calls)
    assert "'vehicle_test_backend'" in s and "'ROS_LOCALHOST_ONLY': '1'" in s
    assert 'domains(live, shadow)' in s


def test_cli_refuses_active_mode_remaps_and_shared_domain():
    from vehicle_test_tools.backend import arguments
    with pytest.raises(ValueError): arguments(['--mode', 'active'])
    with pytest.raises(ValueError): arguments(['--live-domain', '0', '--shadow-domain', '0'])
    with pytest.raises(PermissionError): arguments(['--mode', 'active-closed-course'])
    from vehicle_test_tools.evaluator import arguments as evaluator_arguments
    with pytest.raises(PermissionError): evaluator_arguments(['--mode', 'active-closed-course'])
    with pytest.raises(SystemExit): arguments(['--ros-args', '-r', '/v2x_vehicle_test/observations/bsm:=/v2x/bsm'])


def test_qt_offscreen_fields_and_no_control_buttons(monkeypatch):
    monkeypatch.setenv('QT_QPA_PLATFORM', 'offscreen')
    from PyQt5 import QtWidgets
    from vehicle_test_tools.panel import Window
    import threading
    class Context:
        def ok(self): return False
    class FakeClient:
        station = 4026531841
        status, receipt, message = {}, -float('inf'), ''
        lock, context = threading.RLock(), Context()
        def cancel(self): pass
        def clear(self): pass
        def close(self): pass
    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    window = Window(FakeClient())
    try:
        assert window.scenario.count() == 10
        window.numbers['speed_mps'].setValue(10.)
        assert window.mph.value() == pytest.approx(22.37, abs=.01)
        window.mph.setValue(22.37)
        assert window.numbers['speed_mps'].value() == pytest.approx(10., abs=.01)
        window.refresh()
        assert not window.start_button.isEnabled()
        titles = [b.text().lower() for b in window.findChildren(QtWidgets.QPushButton)]
        assert len(titles) == 3
        window.client.status = dict(isolation_verified=True, localization_fresh=True, active_route=True,
                                    map_available=True, evaluator={'ready': True}, state='IDLE', mode='shadow')
        import time
        window.client.receipt = time.monotonic()
        window.operating_mode.setCurrentText('active-closed-course')
        window.refresh()
        assert not window.start_button.isEnabled()
        assert not any(x in ' '.join(titles) for x in ['engage', 'resume', 'reset', 'kill', 'release'])
    finally:
        window.close()
        app.processEvents()


def test_cancel_pending_request_does_not_close_future_sessions():
    import threading
    from vehicle_test_tools.panel import Client
    class Handle:
        accepted = True
        canceled = False
        def cancel_goal_async(self): self.canceled = True
        def get_result_async(self): return self
        def add_done_callback(self, _cb): pass
    class Future:
        def __init__(self, value): self.value = value
        def result(self): return self.value
    client = Client.__new__(Client)
    client.lock, client.handle = threading.RLock(), None
    client.pending, client.closing, client.cancel_pending = True, False, False
    client.message = ''
    client.cancel()
    assert client.cancel_pending and not client.closing
    handle = Handle()
    client.accepted(Future(handle))
    assert handle.canceled and not client.cancel_pending and not client.closing
