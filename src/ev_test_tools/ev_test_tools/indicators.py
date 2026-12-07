"""SIM ONLY. Indicator groups (Ambulance, V2X, Decision, Ego, Safety) computed from a
monitor snapshot. Pure functions: the RViz panel and the PyQt client only render them.
Colours: grey = no data, green = OK/active, yellow = warning, red = fault."""
from . import commands as C
from .monitor import OWN_SOURCE, WATCHDOG_SOURCE, finite

GREY, GREEN, YELLOW, RED = 'grey', 'green', 'yellow', 'red'
MPH = 2.23694
GROUPS = ('Ambulance', 'V2X', 'Decision', 'Ego', 'Safety')


def fmt(v, n=1, unit=''):
    return '–' if not finite(v) else f'{v:.{n}f}{unit}'


def build(s, scenario=None):
    """{'groups': [{'title', 'items': [{'name', 'color', 'text'}]}], 'big': {...}}"""
    out = {g: [] for g in GROUPS}

    def add(group, name, color, text):
        out[group].append(dict(name=name, color=color, text=text))

    fb, ev, t = s['fb'], s['ev'], s['track'] or {}
    # ---- ambulance ----
    if s['goal_active']:
        add('Ambulance', 'spawned', GREEN, f'yes — scenario {scenario or "(external goal)"}, '
                                           f'station {t.get("station", "–")}')
    else:
        add('Ambulance', 'spawned', GREY, 'no')
    if fb:
        v = fb['ambulance_speed_mps']
        add('Ambulance', 'speed', GREEN, f'{v:.1f} m/s ({v * MPH:.1f} mph), heading {fb["ambulance_heading_deg"]:.0f}°')
        rel = 'oncoming' if s['cls'] in ('ONCOMING', 'WRONG_WAY') else 'behind' if fb['gap_m'] > 0 else 'ahead'
        add('Ambulance', 'gap', GREEN, f'gap {fb["gap_m"]:+.1f} m, distance {fb["distance_m"]:.1f} m — {rel}'
            + (' (passed)' if fb['passed'] else ''))
        lat = t.get('d_lat_m')
        if not finite(lat) and scenario in C.SCENARIOS:
            lat = C.lateral_of(C.SCENARIOS[scenario][3])
        add('Ambulance', 'position', GREEN, f'x {fb["ambulance_x"]:.1f}, y {fb["ambulance_y"]:.1f}; '
                                            f'lane offset {fmt(lat, 2, " m")}')
    else:
        for n in ('speed', 'gap', 'position'):
            add('Ambulance', n, GREY, '–')
    # ---- V2X ----
    for k, name in (('bsm', 'BSM'), ('srm', 'SRM')):
        age = s['ages'].get(k)
        if age is None:
            add('V2X', name, GREY, 'never received')
        else:
            col = GREEN if age <= 1.0 else (RED if s['goal_active'] else GREY)
            add('V2X', name, col, f'{s["rates"].get(k, 0):.1f} Hz, last {age:.1f} s ago')
    inputs = t.get('inputs') or {}
    if t:
        act = inputs.get('active')
        q = ((inputs.get('sources') or {}).get(act) or {}).get('quality') or {}
        qs = ', '.join(f'{k}={v}' for k, v in q.items()) if isinstance(q, dict) else str(q)
        add('V2X', 'source', GREEN, f'{t.get("station")}: {act} (primary {inputs.get("primary")}); '
                                    f'velocity {t.get("velocity_source")}; {qs}')
    else:
        add('V2X', 'source', GREY, 'no track')
    rej = ev.get('rejected_srm')
    nrej = rej if isinstance(rej, int) else (sum(rej.values()) if isinstance(rej, dict) else 0)
    add('V2X', 'rejected', YELLOW if nrej else (GREEN if s['status'] else GREY),
        f'{rej if rej is not None else "–"}; last: {ev.get("last_rejected") or "–"}')
    lm = ev.get('latency_monitor') or {}
    add('V2X', 'latency', GREEN if lm.get('samples') else GREY,
        f'p50 {fmt(lm.get("p50_s"), 3, " s")}, p95 {fmt(lm.get("p95_s"), 3, " s")} ({lm.get("samples", 0)} samples)')
    flags = sorted({str(f) for tr in s['tracks'] for f in (tr.get('flags') or [])
                    if 'conflict' in str(f) or 'mismatch' in str(f)})
    unrel = [tr.get('station') for tr in s['tracks'] if tr.get('unreliable')]
    add('V2X', 'conflict', RED if unrel else YELLOW if flags else (GREEN if t else GREY),
        f'unreliable: {unrel or "no"}; flags: {flags or "none"}')
    amb, rot = ev.get('ambiguous_clusters'), ev.get('rotation_warning')
    add('V2X', 'ambiguity', YELLOW if amb or rot else (GREEN if s['status'] else GREY),
        f'clusters: {amb or "none"}; rotation: {rot or "none"}')
    # ---- decision ----
    add('Decision', 'class', GREEN if s['cls'] else GREY,
        (s['cls'] or '–') + (f'  ({t.get("response")})' if t.get('response') else ''))
    tau, trig = s['tau'], s['trigger_time']
    if finite(tau) and finite(trig) and tau > 0:
        tau_bar = int(min(100, 100 * trig / tau))
        tau_col = RED if tau <= trig else YELLOW if tau <= 2 * trig else GREEN
        tau_text = f'{tau:.1f} s  (trigger {trig:g} s)'
    else:
        tau_bar, tau_col = 0, GREY
        tau_text = '–' + (f'  (trigger {trig:g} s)' if finite(trig) else '')
    add('Decision', 'tau', tau_col, tau_text)
    st = s['state']
    st_col = GREY if st is None else GREEN if st == 'IDLE' else RED if st in ('ERROR', 'FALLBACK_STOP') else YELLOW
    add('Decision', 'yield state', st_col, st or '–')
    mo = s['mo_state']
    add('Decision', 'Move Over', GREY if not mo else GREEN if mo == 'IDLE' else YELLOW,
        f'{mo or "–"}; clearance {fmt(s["clearance"], 2, " m")}')
    ym = s.get('yield_mode')
    mode_reason = s.get('mode_reason') or ''
    add('Decision', 'yield mode', GREY if not ym else GREEN if ym == 'PULL_OVER' else YELLOW,
        f'{ym or "–"}: {mode_reason}')
    shoulder = s.get('shoulder_id')
    ahead = s.get('shoulder_ahead_m')
    add('Decision', 'shoulder', GREEN if shoulder is not None else YELLOW if ym == 'IN_LANE' else GREY,
        f'{shoulder if shoulder is not None else "none"}' + (f' — {ahead:.0f} m ahead' if finite(ahead) else ''))
    odd = ev.get('odd_warning')
    add('Decision', 'ODD', YELLOW if odd else (GREEN if s['status'] else GREY), odd or 'ok')
    # ---- ego ----
    v = s['ego_v']
    add('Ego', 'speed', GREEN if finite(v) else GREY, f'{v:.1f} m/s ({v * MPH:.1f} mph)' if finite(v) else '–')
    add('Ego', 'op mode', GREEN if s['opmode'] == 'AUTONOMOUS' else YELLOW if s['opmode'] else GREY,
        (s['opmode'] or '–') + (' (autonomous available)' if s['auto_ok'] else ''))
    mv = s['maxv'] or {}
    lim = s['limit']
    add('Ego', 'our limit', YELLOW if lim is not None else (GREEN if s['status'] else GREY),
        f'{fmt(lim, 1, " m/s")} src {s["limit_src"] or "–"}; max_velocity {fmt(mv.get("v"), 1)} '
        f'from {mv.get("sender") or "–"}')
    ours = [x for x in s['stopped_sources'] if x in (OWN_SOURCE, WATCHDOG_SOURCE)]
    add('Ego', 'stopped by', RED if ours else GREEN if s['raw'].get('stopped') else GREY,
        f'{", ".join(ours) or "not by us"}; all: {s["stopped_sources"] or "none"}')
    lat = s['lateral']
    add('Ego', 'lateral offset', YELLOW if finite(lat) and abs(lat) > 0.01 else GREEN if finite(lat) else GREY,
        f'{fmt(lat, 2, " m")} (+ = left)')
    actual = s.get('actual_lateral')
    add('Ego', 'offset from original lane', YELLOW if finite(actual) and abs(actual) > .3 else GREEN if finite(actual) else GREY,
        f'{fmt(actual, 2, " m")} (+ = left)')
    ft = ' | '.join(f['detail'] for f in s['factors'] if f.get('detail'))
    add('Ego', 'factor', YELLOW if ft else GREY, ft or 'none')
    # ---- safety ----
    hb_age = s['hb_age']
    if hb_age is None:
        add('Safety', 'heartbeat', RED if s['graph'].get('sim') else GREY, 'missing')
    else:
        add('Safety', 'heartbeat', GREEN if hb_age < 0.5 else RED,
            f'{s["hb_mode"]}, age {hb_age:.1f} s, pid {s["hb_pid"]}'
            + (', watchdog stop adopted' if (s['hb'] or {}).get('watchdog_stop_adopted') else ''))
    sup = s['sup']
    if sup is None:
        add('Safety', 'supervisor', GREY, 'no status')
    else:
        add('Safety', 'supervisor', RED if sup.get('alarm') else YELLOW if sup.get('level') not in ('OK', None)
            else GREEN, f'alarm {sup.get("alarm")}, {sup.get("level")}: {sup.get("message")}')
    wd = WATCHDOG_SOURCE in s['stopped_sources']
    add('Safety', 'watchdog stop', RED if wd else GREEN if s['raw'].get('stopped') else GREY,
        'ACTIVE' if wd else 'not active')
    m = s['mrm']
    add('Safety', 'MRM', GREY if m is None else GREEN if m == 'NORMAL' else RED, m or '–')
    g = s['graph']
    bpp_age = s['ages'].get('bpp')
    if not g.get('sim'):
        add('Safety', 'planner', GREY, 'sim not running')
    elif not g.get('bpp'):
        add('Safety', 'planner', RED, 'behavior_path_planner node MISSING (crashed?)')
    else:
        fresh = bpp_age is not None and bpp_age < 2.0
        add('Safety', 'planner', GREEN if fresh else YELLOW,
            'behavior_path_planner up, ' + (f'path {bpp_age:.1f} s ago' if bpp_age is not None else 'no path yet'))
    return dict(groups=[dict(title=k, items=out[k]) for k in GROUPS],
                big=dict(yield_state=st or '–', yield_color=st_col, tau=tau_text, tau_color=tau_col,
                         tau_bar=tau_bar),
                plot=dict(ego_v=v if finite(v) else None, gap=s['gap'] if finite(s['gap']) else None,
                          tau=tau if finite(tau) else None))


def ready(s):
    g = s['graph']
    return dict(sim=bool(g.get('sim') and g.get('map') and s['opmode']),
                yield_node=bool(s['hb_age'] is not None and s['hb_age'] < 1.0 and s['lock'][0]),
                generator=bool(g.get('generator')))


def enabled(s, busy, run_all):
    """Button enable flags (the backend refuses disabled actions anyway)."""
    ok = s['lock'][0]
    g = s['graph']
    r = ready(s)
    running = bool(busy and busy.startswith('scenario'))
    idle = not busy
    if s['lock'][1].startswith('ROS_DOMAIN_ID'):
        idle = False        # wrong domain: nothing can start (the backend refuses too)
    scen_ok = ok and r['yield_node'] and r['generator'] and idle
    e = dict(
        start_sim=idle and not g.get('vehicle') and not g.get('autoware'),
        start_yield=idle and r['sim'] and not g.get('yield_pid'),
        start_generator=idle and r['sim'] and not g.get('generator'),
        reset=ok and idle, engage=ok and idle, run_all=scen_ok,
        stop=running or bool(run_all),
        confirm_resume=ok and (idle or running), release_yield=ok and (idle or running),
        operator_release=ok and s['mo_state'] == 'HOLD_CLEARANCE',
        watchdog_recovery=ok and (idle or running) and
        s.get('hb_mode') not in ('pulling_over', 'on_shoulder', 'returning') and
        (s.get('sup') or {}).get('last_mode') not in ('pulling_over', 'on_shoulder', 'returning'),
        shutdown=busy != 'shutdown', shutdown_all=busy != 'shutdown', kill_leftovers=not busy)
    for k in C.SCENARIOS:
        e['run_' + k] = scen_ok
    return e
