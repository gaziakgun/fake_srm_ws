"""Read production ROS parameter YAML without constructing a production ROS node.

Only pure configuration objects are created. Every supplied leaf has an explicit
disposition; endpoint names and execution flags can never configure ROS endpoints.
"""
from dataclasses import asdict
import hashlib
import json
import math
from pathlib import Path

import yaml
from cuip_v2x_emergency_yield.ev_node import ev_defaults, move_over_config, RELEVANCE_KEYS, INPUT_KEYS
from cuip_v2x_emergency_yield.ev_coordinator import CoordinatorConfig, SettleConfig
from cuip_v2x_emergency_yield.ev_classifier import ClassifierConfig
from cuip_v2x_emergency_yield.ev_time import TimeConfig
from cuip_v2x_emergency_yield.input_fusion import InputConfig
from cuip_v2x_emergency_yield.follow_policy import FollowConfig
from cuip_v2x_emergency_yield.response_arbiter import TriggerConfig
from cuip_v2x_emergency_yield.yield_decision import Config as DecisionConfig


def flatten(value, prefix=''):
    if not isinstance(value, dict):
        raise ValueError('ROS parameters must be a mapping')
    result = {}
    for key, child in value.items():
        if not isinstance(key, str):
            raise ValueError('Parameter names must be strings')
        name = prefix + key
        leaves = flatten(child, name + '.') if isinstance(child, dict) else {name: child}
        if set(result) & set(leaves):
            raise ValueError('Duplicate flattened parameter: ' + name)
        result.update(leaves)
    return result


class UniqueLoader(yaml.SafeLoader):
    pass


def unique_mapping(loader, node, deep=False):
    result = {}
    for k, v in node.value:
        key = loader.construct_object(k, deep=deep)
        if key in result:
            raise ValueError('Duplicate YAML key: ' + str(key))
        result[key] = loader.construct_object(v, deep=deep)
    return result


UniqueLoader.add_constructor(yaml.resolver.BaseResolver.DEFAULT_MAPPING_TAG, unique_mapping)


class AlgorithmConfiguration:
    def __init__(self, path=None, node_name='/emergency_yield', allow_test_stations=False):
        self.supplied, self.digest = {}, None
        self.path = str(Path(path).resolve()) if path else None
        self.node_name, self.allow_test_stations = node_name, allow_test_stations
        if path:
            raw = Path(path).read_bytes()
            self.digest = hashlib.sha256(raw).hexdigest()
            document = yaml.load(raw, Loader=UniqueLoader)
            if not isinstance(document, dict):
                raise ValueError('Expected ROS node-selector parameter YAML')
            selectors = ['/**', node_name.lstrip('/'), node_name]
            unsupported = set(document) - set(selectors)
            if unsupported:
                raise ValueError('Unsupported/ambiguous YAML node selectors: ' + ', '.join(sorted(unsupported)))
            for selector in dict.fromkeys(selectors):
                if selector in document:
                    block = document[selector]
                    if not isinstance(block, dict) or set(block) != {'ros__parameters'}:
                        raise ValueError('Expected ros__parameters under ' + selector)
                    self.supplied.update(flatten(block['ros__parameters']))
            if not self.supplied:
                raise ValueError('No parameters match ' + node_name)
        try:
            json.dumps(self.supplied, allow_nan=False)
        except (ValueError, TypeError) as exc:
            raise ValueError('Parameters must contain finite JSON-compatible values') from exc
        defaults = dict(ev_defaults(), **asdict(DecisionConfig()))
        defaults.update(srm_timeout_s=1., station_id=19, monitored_station_ids=[],
                        control_update_rate_hz=10., planning_factors_base_link_to_front_m=4.049)
        defaults['planning_factors.base_link_to_front_m'] = defaults.pop('planning_factors_base_link_to_front_m')
        # Retain the previous explicit demonstration mode only when no YAML is given.
        if not path:
            defaults.update({'ev_classifier.enabled': True, 'trigger_mode': 'time',
                             'oncoming.enabled': True, 'crossing.enabled': True,
                             'move_over.enabled': True, 'host_clock_check': 'assume_synced'})
        for key, value in self.supplied.items():
            if key in defaults:
                expected = defaults[key]
                valid = (type(value) is bool if type(expected) is bool else
                         type(value) is int if type(expected) is int else
                         type(value) in (int, float) and math.isfinite(value) if type(expected) is float else
                         isinstance(value, type(expected)))
                if not valid:
                    raise ValueError('Invalid type or nonfinite parameter: ' + key)
        self.p = dict(defaults, **self.supplied)
        p = self.p
        if any(type(i) is not int or not 0 <= i <= 0xffffffff for i in p['monitored_station_ids']):
            raise ValueError('Invalid monitored_station_ids')
        if type(p['station_id']) is not int or not 0 <= p['station_id'] <= 0xffffffff:
            raise ValueError('Invalid station_id')
        if p['srm_timeout_s'] <= 0:
            raise ValueError('srm_timeout_s must be positive')
        for key in ('trigger_time_in_lane_s', 'trigger_time_oncoming_s', 'trigger_time_pullover_s'):
            if type(p[key]) not in (int, float) or not 0 < p[key] < 600:
                raise ValueError(key + ' must be in (0,600) seconds')
        if not 0 < p['control_update_rate_hz'] <= 100:
            raise ValueError('control_update_rate_hz must be in (0,100]')
        if p['host_clock_check'] not in ('auto', 'assume_synced', 'unsynced'):
            raise ValueError('Invalid host_clock_check')
        self.used = set()

        def take(key):
            self.used.add(key)
            return p[key]

        self.enabled = take('ev_classifier.enabled')
        self.period = 1. / take('control_update_rate_hz')
        self.coordinator = CoordinatorConfig(**{k: take(k) for k in
            ('max_tracks', 'srm_timeout_s', 'max_extrapolation_s', 'lost_forget_s')},
            crossing_clear_m=take('crossing.clear_m'), crossing_hold_max_s=take('crossing.hold_max_s'))
        self.time = TimeConfig(source=take('srm_time_source'), **{k: take(k) for k in
            ('max_srm_age_s', 'max_future_skew_s', 'max_clock_offset_s', 'max_latency_jitter_s',
             'clock_window_s', 'delay_window_s', 'latency_window_s')})
        self.classifier = ClassifierConfig(**{k: take(('relevance.' if k in RELEVANCE_KEYS else 'classify.')+k)
                                              for k in ClassifierConfig.__dataclass_fields__})
        self.input = InputConfig(**{k: take(INPUT_KEYS.get(k, 'input.'+k))
                                    for k in InputConfig.__dataclass_fields__})
        self.follow = FollowConfig(**{k: take('planning_factors.base_link_to_front_m' if k == 'base_link_to_front_m'
                                               else 'follow.'+k) for k in FollowConfig.__dataclass_fields__})
        self.settle = SettleConfig(**{k: take(k) for k in SettleConfig.__dataclass_fields__})
        self.move_over = move_over_config(p)
        for k in asdict(self.move_over):
            take('follow.'+k if k in ('comfort_decel_mps2', 'max_decel_mps2') else
                 'planning_factors.base_link_to_front_m' if k == 'base_link_to_front_m' else 'move_over.'+k)
        self.trigger = TriggerConfig(**{k: take(v) for k, v in {
            'trigger_mode': 'trigger_mode', 'trigger_time_s': 'trigger_time_in_lane_s',
            'max_trigger_distance_m': 'max_trigger_distance_m',
            'yield_trigger_distance_m': 'yield_trigger_distance_m', 'yield_release_distance_m': 'yield_release_distance_m',
            'behind_close_yield_m': 'classify.behind_close_yield_m', 'oncoming_enabled': 'oncoming.enabled',
            'oncoming_trigger_time_s': 'trigger_time_oncoming_s', 'crossing_enabled': 'crossing.enabled',
            'crossing_stop_margin_m': 'crossing.stop_margin_m', 'crossing_entry_gap_m': 'crossing.entry_gap_m',
            'crossing_response_time_s': 'crossing.response_time_s',
            'crossing_front_offset_m': 'planning_factors.base_link_to_front_m',
            'crossing_comfort_decel_mps2': 'follow.comfort_decel_mps2',
            'crossing_max_decel_mps2': 'follow.max_decel_mps2'}.items()})
        self.decision = DecisionConfig(**{k: take(k) for k in DecisionConfig.__dataclass_fields__})
        for k in ('station_id', 'monitored_station_ids', 'relevance.lookback_m', 'relevance.lookahead_m',
                  'host_clock_check', 'host_max_clock_offset_s', 'host_clock_period_s'):
            take(k)
        for k in ('host_max_clock_offset_s', 'host_clock_period_s', 'relevance.lookback_m', 'relevance.lookahead_m'):
            if not math.isfinite(p[k]) or p[k] <= 0:
                raise ValueError(k + ' must be finite and positive')

    def permits(self, station):
        ids = self.p['monitored_station_ids']
        return not ids or station in ids or (self.allow_test_stations and 0xf0000000 <= station <= 0xffffffff)

    def report(self):
        unsupported = {k: {'value': v, 'reason': self.reason(k)}
                       for k, v in self.supplied.items() if k not in self.used}
        return dict(path=self.path, sha256=self.digest, node_selector=self.node_name,
                    configured=bool(self.path), applied={k: self.p[k] for k in sorted(self.used)},
                    defaulted=sorted(self.used-set(self.supplied)), unsupported=unsupported,
                    differences={'execute_actions': False, 'use_sim_time': False,
                        'localization_receipt_timeout_s': .5, 'localization_stamp_age_max_s': 1., 'stop_accepted': False, 'resume_ready': False,
                        'autonomous_ready': 'hypothetical true during manual drives',
                        'allow_reserved_test_stations': self.allow_test_stations,
                        'endpoints': 'fixed isolated topics; production endpoint parameters are never used',
                        'native_planner': 'not instantiated; shoulder presets disabled'},
                    limitations=['Pure classifier/coordinator/in-lane decision parity only',
                        'SRM timeout hold grants, re-trigger suppression, physical stop adoption and native maneuvers are not emulated',
                        'Classifier-disabled legacy distance-only mode is not evaluated'] if not self.enabled else
                        ['SRM timeout hold grants, re-trigger suppression, physical stop adoption and native maneuvers are not emulated'])

    @staticmethod
    def reason(key):
        if key == 'execute_actions' or key.startswith(('native_pull_over.', 'pullover.', 'pull_over.', 'watchdog.')):
            return 'Execution, shoulder screening or watchdog integration unavailable in shadow mode'
        if key.startswith('shadow_evaluation.'):
            return ('Real-coordinator hypothetical evaluation switch; the independent evaluator always '
                    'assumes hypothetical autonomous readiness')
        if key in ('srm_topic', 'bsm_topic', 'ego_topic', 'route_topic', 'trajectory_topic', 'stop_service', 'request_source'):
            return 'Production endpoint deliberately replaced by fixed isolated endpoints'
        return 'Not implemented in the shadow evaluator; no parity claim for this parameter'
