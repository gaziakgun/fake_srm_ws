"""Reuse the real adapters/coordinator as pure Python. Never instantiate ROS yield nodes."""
import json
from cuip_v2x_emergency_yield.bsm_adapter import read_bsm, emergency_active
from cuip_v2x_emergency_yield.srm_adapter import read_srm
from cuip_v2x_emergency_yield.ev_coordinator import EvCoordinator
from cuip_v2x_emergency_yield.ev_time import TimeConfig
from cuip_v2x_emergency_yield.move_over import MoveOverConfig
from cuip_v2x_emergency_yield.response_arbiter import TriggerConfig
from cuip_v2x_emergency_yield.route_geometry import RouteCorridor
from cuip_v2x_emergency_yield.yield_decision import YieldDecision, Observation


class ShadowAlgorithm:
    def __init__(self):
        self.coordinator = EvCoordinator(
            time_config=TimeConfig(source='auto'),
            trigger_config=TriggerConfig(trigger_mode='time', trigger_time_s=15.,
                                         oncoming_enabled=True, crossing_enabled=True),
            move_over_config=MoveOverConfig(enabled=True))
        self.world_version = None
        self.yield_policy = YieldDecision()

    def __call__(self, messages, world, ego, mono, utc):
        if self.world_version != world.version:
            self.coordinator.set_corridor(RouteCorridor(world.graph, world.route_ids))
            self.world_version = world.version
        for source, value in messages.items():
            text = json.dumps(value, allow_nan=False)
            observation = (read_bsm(text, utc) if source == 'bsm' else
                           read_srm(text, utc, monitored=[], prefer_j2735=True))
            if source == 'bsm' and not emergency_active(observation):
                continue
            x, y = world.projector.forward(observation.lat, observation.lon)
            self.coordinator.ingest(observation, x, y, utc, mono, True)
        self.coordinator.step(utc, mono, (ego.x, ego.y), ego.speed)
        status = self.coordinator.status(mono)
        decision = self.coordinator.decision
        focus = next((e for e in self.coordinator.entries if decision and e.station == decision.focus), None)
        status['selected_maneuver'] = focus.response if focus else 'NONE'
        # Hypothetical autonomous readiness evaluates intent during manual shadow drives.
        # Stop acceptance/resume are never fabricated, and no action intent is executed.
        observation = Observation(valid=bool(focus and focus.facts.valid),
            sample_time=utc, distance=focus.facts.distance if focus else float('inf'),
            autonomous=True, route_ready=True, ego_speed=ego.speed,
            trigger=bool(decision and decision.trigger), clear=bool(decision and decision.clear))
        action = self.yield_policy.step(utc, observation)
        status['coordinator_state'] = self.yield_policy.state
        status['shadow_action_intent'] = action
        status['shadow_policy_reason'] = self.yield_policy.reason
        status['physical_stop_accepted'] = False
        status['policy_assumptions'] = dict(autonomous_ready=True, route_ready=True, stop_accepted=False, resume_ready=False)
        status['requested_lateral_offset_m'] = None
        status['selected_shoulder_id'] = None
        status['shoulder_distance_m'] = None
        status['maneuver_feasibility'] = 'NOT_ASSESSED: native planner and occupancy are not connected'
        status['planning_factors'] = []
        status['warnings'] = [str(item[1]) for item in self.coordinator.warnings[-10:]]
        status['execute_actions'] = False
        status['tau_definition'] = 'Existing classifier tau; behind gap / ambulance route speed, oncoming gap / meeting speed'
        return status
