"""Mode selection cannot authorize or construct a physical vehicle interface."""
from dataclasses import replace
import json
import threading
import time
from types import SimpleNamespace

import pytest

from vehicle_test_tools.delivery import (
    OperatingProfile, ShadowDelivery, SimulatedActiveDelivery, REQUIRED_ACTIVE_REVIEWS,
)
from vehicle_test_tools.model import Config
from vehicle_test_tools import policy as P


@pytest.mark.parametrize('mode,delivery,topics', [
    ('shadow', ShadowDelivery, (P.SRM, P.BSM)),
    ('simulation-validation', SimulatedActiveDelivery, (P.SIM_SRM, P.SIM_BSM)),
])
def test_fixed_delivery_contracts(mode, delivery, topics):
    profile = OperatingProfile(mode)
    assert type(profile.create_delivery({})) is delivery
    assert (profile.srm, profile.bsm) == topics
    assert OperatingProfile().mode == 'shadow'


@pytest.mark.parametrize('change', [
    {'delivery': 'vehicle'}, {'physical_actuation_enabled': True},
    {'physical_actuation_enabled': 0}, {'srm_topic': '/v2x/srm'},
    {'operator_authorized': True}, {'required_external_reviews': []},
])
@pytest.mark.parametrize('mode', ['shadow', 'simulation-validation', 'active-closed-course'])
def test_profile_edits_cannot_change_delivery_or_authorize(mode, change, monkeypatch):
    document = dict(OperatingProfile(mode).document, **change)
    monkeypatch.setattr('vehicle_test_tools.delivery.yaml.safe_load', lambda _: document)
    with pytest.raises(ValueError, match='non-actuating'):
        OperatingProfile(mode)


def test_active_factory_and_direct_node_construction_refuse_before_ros(monkeypatch):
    from rclpy.node import Node
    from vehicle_test_tools.backend import Backend
    from vehicle_test_tools.evaluator import Evaluator

    def no_ros(*args, **kwargs):
        pytest.fail('Disabled mode attempted to initialize a ROS node')

    monkeypatch.setattr(Node, '__init__', no_ros)
    profile = OperatingProfile('active-closed-course')
    assert profile.document['required_external_reviews'] == list(REQUIRED_ACTIVE_REVIEWS)
    for construct in (lambda: profile.create_delivery({}),
                      lambda: Backend(None, None, mode=profile.mode),
                      lambda: Evaluator(None, mode=profile.mode)):
        with pytest.raises(PermissionError, match='disabled pending'):
            construct()


@pytest.mark.parametrize('selected,backend', [
    ('shadow', 'simulation-validation'), ('simulation-validation', 'shadow'),
    ('shadow', None), ('active-closed-course', 'shadow'),
])
def test_client_rejects_mode_mismatch_before_action_send(selected, backend):
    from vehicle_test_tools.panel import Client
    client = Client.__new__(Client)
    client.lock = threading.RLock()
    client.status, client.receipt = {'mode': backend}, time.monotonic()
    # No action client exists: rejecting here proves no request is sent.
    with pytest.raises((ValueError, PermissionError)):
        client.start(replace(Config(), operating_mode=selected))


@pytest.mark.parametrize('change', [{'mode': 'simulation-validation'}, {'configuration': {}}])
def test_backend_stops_if_evaluator_profile_changes_during_run(change):
    from vehicle_test_tools.backend import Backend
    configuration = SimpleNamespace(report=lambda: {'sha256': 'expected'})
    backend = SimpleNamespace(require_evaluator=True, configuration=configuration,
                              profile=OperatingProfile(), evaluation_receipt=10.)
    backend.evaluation = dict(ready=True, mode='shadow', configuration=configuration.report())
    backend.evaluation.update(change)
    with pytest.raises(ValueError, match='profile/configuration differs'):
        Backend.evaluate_shadow(backend, None, None, None, 10., 0.)


@pytest.mark.parametrize('change', [{'mode': 'simulation-validation'}, {'configuration': {}}])
def test_evaluator_discards_tracks_on_generator_profile_mismatch(change):
    from vehicle_test_tools.evaluator import Evaluator
    configuration = SimpleNamespace(report=lambda: {'sha256': 'expected'})
    evaluator = SimpleNamespace(profile=OperatingProfile(), configuration=configuration,
                                algorithm=object(), last_algorithm={'tracks': [1]}, generator_active=True)
    status = dict(mode='shadow', configuration=configuration.report(), state='RUNNING')
    status.update(change)
    Evaluator.on_generator_status(evaluator, SimpleNamespace(data=json.dumps(status)))
    assert evaluator.generator_error and not evaluator.generator_active
    assert evaluator.algorithm is None and evaluator.last_algorithm == {}
