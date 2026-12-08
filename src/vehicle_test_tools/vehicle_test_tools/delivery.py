"""Shared observation delivery contracts. No implementation can publish to a vehicle.

The active interface is intentionally a permanent refusal. Configuration files,
GUI selections and checklist booleans cannot authorize or instantiate it.
"""
import copy
import json
from pathlib import Path
import yaml
from fake_srm_generator.srm_builder import j2735_time_fields, srm_qos
from fake_srm_generator.bsm_builder import sec_mark
from . import policy as P

MODES = ('shadow', 'simulation-validation', 'active-closed-course')
FAULTS = ('none', 'packet-loss', 'delayed', 'stale', 'duplicates', 'malformed', 'source-switching')
REQUIRED_ACTIVE_REVIEWS = (
    'explicit_operator_authorization', 'dedicated_safety_review',
    'verified_external_v2x_isolation', 'independent_emergency_stop', 'closed_course_preflight',
)
DELIVERY_CONTRACTS = {
    'shadow': 'isolated_shadow',
    'simulation-validation': 'isolated_simulated_active_contract',
    'active-closed-course': 'disabled_vehicle_interface',
}


class OperatingProfile:
    def __init__(self, mode='shadow'):
        if mode not in MODES:
            raise ValueError('Unknown operating mode: ' + mode)
        self.mode = mode
        root = Path(__file__).resolve().parents[1] / 'config'
        if not root.exists():
            from ament_index_python.packages import get_package_share_directory
            root = Path(get_package_share_directory('vehicle_test_tools')) / 'config'
        self.document = yaml.safe_load((root/(mode+'.yaml')).read_text())
        expected = dict(mode=mode, delivery=DELIVERY_CONTRACTS[mode], physical_actuation_enabled=False)
        if mode == 'active-closed-course':
            expected['required_external_reviews'] = list(REQUIRED_ACTIVE_REVIEWS)
        if (not isinstance(self.document, dict) or self.document != expected
                or self.document.get('physical_actuation_enabled') is not False):
            raise ValueError('Invalid non-actuating test profile')
        self.srm, self.bsm = (P.SIM_SRM, P.SIM_BSM) if mode == 'simulation-validation' else (P.SRM, P.BSM)

    def require_enabled(self):
        if self.mode == 'active-closed-course':
            ActiveVehicleDelivery()

    def create_delivery(self, publishers, fault='none'):
        """Select a fixed test transport; profile files cannot supply endpoints."""
        self.require_enabled()
        delivery = SimulatedActiveDelivery if self.mode == 'simulation-validation' else ShadowDelivery
        return delivery(publishers, fault)


class ActiveVehicleDelivery:
    def __init__(self, *_args, **_kwargs):
        raise PermissionError('Active vehicle delivery is disabled pending separate deployment and safety review; '
                              'authorization, external V2X isolation, independent emergency stop and closed-course preflight are required')


class ShadowDelivery:
    qos = staticmethod(srm_qos)

    def __init__(self, publishers, fault='none'):
        if fault not in FAULTS:
            raise ValueError('Unknown transport fault profile')
        self.publishers, self.fault = publishers, fault
        self.pending = []
        self.counts = dict(sent=0, dropped=0, delayed=0, duplicated=0, malformed=0)

    def send(self, messages, sample, now):
        for source, value in messages.items():
            n, elapsed = sample['count'], sample['elapsed_s']
            if self.fault == 'packet-loss' and n % 3 == 0 or self.fault == 'source-switching' and source == 'bsm' and 2 <= elapsed < 4:
                self.counts['dropped'] += 1
                continue
            if self.fault == 'stale':
                value = copy.deepcopy(value)
                utc = sample['utc'] - 2.
                if source == 'srm':
                    body = value['srm']['value'][1]
                    body['timeStamp'], body['second'] = j2735_time_fields(utc)
                else:
                    value['value'][1]['coreData']['secMark'] = sec_mark(utc)
            text = json.dumps(value, allow_nan=False)
            if self.fault == 'malformed' and n % 3 == 0:
                text = '{invalid-json'
                self.counts['malformed'] += 1
            delay = .15 if self.fault == 'delayed' else 0.
            if delay:
                self.counts['delayed'] += 1
            copies = 2 if self.fault == 'duplicates' else 1
            self.counts['duplicated'] += copies-1
            for index in range(copies):
                self.pending.append((now+delay+index*.02, source, text))
        self.flush(now)

    def flush(self, now):
        waiting, self.pending = self.pending, []
        for due, source, text in waiting:
            if due <= now:
                self.publishers[source](text)
                self.counts['sent'] += 1
            else:
                self.pending.append((due, source, text))

    def clear(self):
        self.pending.clear()


class SimulatedActiveDelivery(ShadowDelivery):
    """Exercises the candidate delivery contract entirely on test-domain topics.

    It has no reference to production endpoints or the disabled active adapter.
    """
