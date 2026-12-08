"""Production adapters and pure policies; no production ROS node is instantiated."""
import json
from cuip_v2x_emergency_yield.bsm_adapter import read_bsm, emergency_active
from cuip_v2x_emergency_yield.srm_adapter import read_srm
from cuip_v2x_emergency_yield.ev_coordinator import EvCoordinator
from cuip_v2x_emergency_yield.ev_time import host_synced
from cuip_v2x_emergency_yield.route_geometry import RouteCorridor
from cuip_v2x_emergency_yield.yield_decision import YieldDecision, Observation
from .configuration import AlgorithmConfiguration


class ShadowAlgorithm:
    def __init__(self, configuration=None):
        self.configuration = configuration or AlgorithmConfiguration()
        c = self.configuration
        self.coordinator = EvCoordinator(c.coordinator, c.time, c.classifier, c.trigger,
                                         c.follow, c.settle, c.input, c.move_over)
        self.world_version = None
        self.yield_policy = YieldDecision(c.decision)
        self.yield_station = None
        self.clock, self.clock_checked = {'synced': False, 'source': 'not checked'}, -float('inf')
        self.counts = {s: dict(received=0, accepted=0, rejected=0, ignored=0, last_error='') for s in ('srm', 'bsm')}

    def prepare_world(self, world):
        if self.world_version != world.version:
            p = self.configuration.p
            self.coordinator.set_corridor(RouteCorridor(world.graph, world.route_ids,
                getattr(world, 'alternatives', None), p['relevance.lookback_m'], p['relevance.lookahead_m']))
            self.world_version = world.version

    def ingest_text(self, source, text, world, mono, utc):
        """Same parsing/activity/clock/fusion path as production on_srm/on_bsm.

        Called only by ROS subscription callbacks in the evaluator executable.
        The callable dictionary convenience below exists solely for pure unit tests.
        """
        stats = self.counts[source]
        stats['received'] += 1
        c, p = self.configuration, self.configuration.p
        if not c.enabled or not getattr(c.input, source+'_enabled'):
            stats['ignored'] += 1
            return False
        try:
            ids = () if c.allow_test_stations else tuple(p['monitored_station_ids'])
            obs = (read_bsm(text, utc, ids) if source == 'bsm' else
                   read_srm(text, utc, p['station_id'], ids, prefer_j2735=True))
            if not c.permits(obs.station_id):
                raise ValueError('Station not monitored')
            if source == 'bsm':
                active, reason = emergency_active(obs)
                if not active:
                    stats['ignored'] += 1
                    stats['last_error'] = reason
                    return False
            self.prepare_world(world)
            x, y = world.projector.forward(obs.lat, obs.lon)
            alt = world.projector.forward(obs.alt_lat, obs.alt_lon) if obs.alt_lat is not None else None
            if mono-self.clock_checked >= p['host_clock_period_s']:
                self.clock = host_synced(p['host_clock_check'], p['host_max_clock_offset_s'])
                self.clock_checked = mono
            accepted, reason = self.coordinator.ingest(obs, x, y, utc, mono,
                self.clock.get('synced', False), protected=(self.yield_station,), alt_xy=alt)
            stats['accepted' if accepted else 'rejected'] += 1
            stats['last_error'] = '' if accepted else reason
            return accepted
        except (ValueError, TypeError, KeyError, OverflowError) as exc:
            stats['rejected'] += 1
            stats['last_error'] = str(exc)
            return False

    def step(self, world, ego, mono, utc):
        self.prepare_world(world)
        self.coordinator.step(utc, mono, (ego.x, ego.y), ego.speed,
                              self.yield_policy.active, self.yield_station)
        status = self.coordinator.status(mono)
        decision = self.coordinator.decision
        focus = next((e for e in self.coordinator.entries if decision and e.station == decision.focus), None)
        if self.yield_policy.active is False:
            self.yield_station = focus.station if focus else None
        status['selected_maneuver'] = focus.response if focus else 'NONE'
        observation = Observation(valid=bool(self.configuration.enabled and focus and focus.facts.valid),
            sample_time=utc, distance=focus.facts.distance if focus else float('inf'),
            autonomous=True, route_ready=True, ego_speed=ego.speed,
            trigger=bool(decision and decision.trigger), clear=bool(decision and decision.clear))
        action = self.yield_policy.step(utc, observation)
        status.update(coordinator_state=self.yield_policy.state, shadow_action_intent=action,
            shadow_policy_reason=self.yield_policy.reason, physical_stop_accepted=False,
            policy_assumptions=dict(autonomous_ready=True, route_ready=True, stop_accepted=False, resume_ready=False),
            requested_lateral_offset_m=None, selected_shoulder_id=None, shoulder_distance_m=None,
            maneuver_feasibility='NOT_ASSESSED: native planner and occupancy are not connected',
            planning_factors=[], warnings=[str(item[1]) for item in self.coordinator.warnings[-10:]],
            execute_actions=False, message_path='ROS subscriptions', input_counts=self.counts,
            host_clock=self.clock, classifier_enabled=self.configuration.enabled,
            configuration=self.configuration.report(),
            tau_definition='Existing classifier tau; behind gap / ambulance route speed, oncoming gap / meeting speed')
        self.coordinator.events.clear()
        self.coordinator.warnings.clear()
        self.coordinator.mo_events.clear()
        return status

    def __call__(self, messages, world, ego, mono, utc):
        """Pure unit-test entry only; never called by either ROS executable."""
        for source, value in messages.items():
            self.ingest_text(source, json.dumps(value, allow_nan=False), world, mono, utc)
        return self.step(world, ego, mono, utc)
