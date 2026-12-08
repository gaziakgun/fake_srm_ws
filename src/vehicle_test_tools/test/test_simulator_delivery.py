import json
import threading
import time
from types import SimpleNamespace as NS

import pytest
from std_msgs.msg import String
from fake_srm_generator.srm_builder import build_srm
from fake_srm_generator.bsm_builder import build_bsm
from vehicle_test_tools.simulator_delivery import (
    SimulatorDelivery, SimulatorSink, station_id, validate_domains, DEFAULT_STATION, TOPICS,
)


@pytest.mark.parametrize('value', [19, -1, None, True, 0x100000000, 'invalid'])
def test_station_binding_refuses_non_test_ids(value):
    with pytest.raises(ValueError): station_id(value)


def test_station_binding_supports_reproducible_hex_and_decimal():
    assert station_id('0xf0000001') == station_id('4026531841') == DEFAULT_STATION


@pytest.mark.parametrize('live,shadow', [(0,191), (180,0), (180,180), (180,233)])
def test_only_separate_reserved_simulator_domains(live, shadow, monkeypatch):
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.delenv('CYCLONEDDS_URI', raising=False)
    with pytest.raises(ValueError): validate_domains(live, shadow)


def test_transport_settings_and_cli_cannot_enable_vehicle_delivery(monkeypatch):
    from vehicle_test_tools.backend import arguments
    for args in [
        ['--simulator-delivery'],
        ['--simulator-delivery', '--station-id', '19'],
        ['--simulator-delivery', '--station-id', '0xf0000001', '--mode', 'shadow'],
        ['--station-id', '0xf0000001'],
    ]:
        with pytest.raises(ValueError): arguments(args)
    with pytest.raises(PermissionError): arguments(['--mode', 'active-closed-course'])
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '0')
    with pytest.raises(PermissionError): validate_domains(160,161)
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setenv('CYCLONEDDS_URI', 'custom')
    with pytest.raises(PermissionError): validate_domains(160,161)


@pytest.mark.parametrize('source', ['srm', 'bsm'])
def test_exact_payload_forwarding_session_station_and_cancel(source):
    now = time.time()
    messages = []
    backend = NS(lock=threading.RLock(), engine=NS(state='RUNNING', isolation_error=''),
                 started_utc=now-.1, shutting_down=False)
    delivery = SimulatorDelivery.__new__(SimulatorDelivery)
    delivery.backend, delivery.station = backend, DEFAULT_STATION
    delivery.sent, delivery.rejected = dict(srm=0,bsm=0), 0
    delivery.check = lambda: ''
    delivery.sink = NS(outputs={source: NS(publish=lambda msg: messages.append(msg.data))})
    def payload(station=DEFAULT_STATION, timestamp=now):
        kw=dict(lat=35.,lon=-85.,station_id=station,source_utc=timestamp,heading_deg=90.,speed_mps=15.)
        value = build_srm(**kw) if source=='srm' else build_bsm(**kw)
        return String(data=json.dumps(value, indent=3))
    msg = payload()
    delivery.receive(source,msg)
    assert messages == [msg.data]  # exact text, including whitespace/source fields
    delivery.receive(source,payload(station=DEFAULT_STATION+1))
    delivery.receive(source,payload(timestamp=now-.5))
    delivery.receive(source,String(data='{invalid'))
    assert len(messages)==1 and delivery.rejected==3
    backend.engine.state='COMPLETED'
    delivery.receive(source,msg)
    assert len(messages)==1


@pytest.mark.parametrize('problem', ['no_simulator','hardware','no_yield','competing_source','missing_input','no_sim_odometry'])
def test_target_graph_refuses_vehicle_and_non_simulator_interfaces(problem):
    nodes=['simple_planning_simulator','emergency_yield','vehicle_test_simulator_delivery']
    if problem=='no_simulator': nodes.remove('simple_planning_simulator')
    if problem=='no_yield': nodes.remove('emergency_yield')
    if problem=='hardware': nodes.append('pacmod_interface')
    def publishers(topic):
        if topic in TOPICS.values():
            name='unexpected_radio' if problem=='competing_source' else 'vehicle_test_simulator_delivery'
            return [NS(node_name=name,topic_type='std_msgs/msg/String')]
        if 'kinematic_state' in topic and problem!='no_sim_odometry':
            return [NS(node_name='simple_planning_simulator',topic_type='nav_msgs/msg/Odometry')]
        return []
    sink=NS(get_node_names_and_namespaces=lambda:[(n,'/') for n in nodes],
            get_name=lambda:'vehicle_test_simulator_delivery', clients=[],services=[],subscriptions=[],
            get_publishers_info_by_topic=publishers,
            get_subscriptions_info_by_topic=lambda t: [] if problem=='missing_input' else
                [NS(node_name='emergency_yield',topic_type='std_msgs/msg/String')])
    assert SimulatorSink.check(sink)
