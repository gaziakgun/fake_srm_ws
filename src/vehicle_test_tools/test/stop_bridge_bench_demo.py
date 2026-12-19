"""BENCH ONLY — NO PHYSICAL VEHICLE. End-to-end isolated demonstration driven through the existing panel (H2 S3/S4).

  python3 test/stop_bridge_bench_demo.py --out <dir> [--gap 250]

Starts vehicle_test_tools.bench_stack.Stack on the reserved localhost domains 143 (emulated vehicle), 144 (replica)
and 145 (shadow) with the existing backend + evaluator (stop-bridge bench delivery), then runs the EXISTING panel
(vehicle_test_tools.panel.Window, bench mode) in this process on Qt's offscreen platform and presses its real buttons:
"Start Virtual Emergency Vehicle" (behind preset), later "BENCH operator: confirm resume". The panel's review dialogs
are answered Yes automatically and their texts are recorded. Screenshots of the panel, a 10 Hz timeline and the
plots are written to --out. Not a test (pytest does not collect it). Never domain 5; no DBW; no actuator.
"""
import argparse
import csv
import json
import os
import sys
import time
from pathlib import Path

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
os.environ['ROS_LOCALHOST_ONLY'] = '1'
os.environ.pop('CYCLONEDDS_URI', None)

BLUE, ORANGE, INK, INK2, GRID = '#257de0', '#f47230', '#191919', '#666666', '#e6e6e6'
STATES = ['IDLE', 'MONITORING', 'STOPPING', 'WAITING_FOR_AMBULANCE', 'RESUMING']


def run(out, gap, vehicle, replica, shadow):
    from PyQt5 import QtWidgets
    from vehicle_test_tools.bench_stack import COORDINATOR_SOURCE, WATCHDOG_SOURCE, Stack, jsonl
    from vehicle_test_tools.bench_view import BenchMonitor
    from vehicle_test_tools.panel import Client, Window

    out.mkdir(parents=True, exist_ok=True)
    dialogs, events, rows = [], [], []
    stack = Stack(out / 'logs', vehicle, replica, shadow, cruise=8., bsm_source=False, arm='bench-demo:bench-only')
    app = window = bench = client = None
    t0 = time.monotonic()

    def event(name, **extra):
        events.append(dict(t=round(time.monotonic() - t0, 3), wall=time.time(), event=name, **extra))
        print(f'[demo] {events[-1]["t"]:7.2f} s  {name} {extra if extra else ""}', flush=True)

    def answer_yes(_parent, title, text, *_a, **_k):
        dialogs.append(dict(t=round(time.monotonic() - t0, 3), title=title, text=text))
        return QtWidgets.QMessageBox.Yes

    def shot(name):
        app.processEvents()
        window.grab().save(str(out / f'panel_{len(events):02d}_{name}.png'))

    def sample():
        c, sup, p = stack.coordinator(), stack.supervisor(), stack.plant_status()
        ack = c.get('stop_acknowledgment') or {}
        gen = (client.status or {}).get('sample') or {}
        src = stack.sources() or []
        rows.append(dict(t=round(time.monotonic() - t0, 3), speed=p.get('speed'), a_cmd=p.get('a_cmd'),
                         a_sim=p.get('a_sim'), x=p.get('x'), gen_active=gen.get('active'),
                         rel_long_m=gen.get('relative_longitudinal_m') if gen.get('active') else None,
                         distance_m=gen.get('distance_m') if gen.get('active') else None,
                         catchup_s=gen.get('relative_catchup_time_s') if gen.get('active') else None,
                         coord_tta_s=c.get('tta_s'), coord_distance_m=c.get('distance_m'), state=c.get('state'),
                         recommended=c.get('recommended_action'), executed=c.get('executed_action'),
                         ownership=ack.get('ownership_state'), coord_in_gate=COORDINATOR_SOURCE in src,
                         watchdog_in_gate=WATCHDOG_SOURCE in src, sup_alarm=sup.get('alarm'),
                         bridge_yield=stack.bridge_state('yield'), bridge_watchdog=stack.bridge_state('watchdog'),
                         relay_trusted=(stack.status('relay') or {}).get('gate_trusted'),
                         standstill_confirmed=(ack.get('standstill') or {}).get('confirmed_under_own_stop')))

    def pump(seconds=0., until=None, what='', timeout=120.):
        end = time.monotonic() + (timeout if until else seconds)
        last = 0.
        while time.monotonic() < end:
            app.processEvents()
            if time.monotonic() - last >= .1:
                sample()
                last = time.monotonic()
            if until is not None:
                try:
                    if until():
                        return
                except (KeyError, TypeError, AttributeError):
                    pass
            time.sleep(.01)
        if until is not None:
            st = client.status or {} if client else {}
            raise RuntimeError('timeout: ' + what + ' | ' + stack.describe() + f" | backend {st.get('state')}: "
                               f"{st.get('reason')} isolation_error={st.get('isolation_error')!r} "
                               f"delivery={(st.get('stop_bridge_bench_delivery') or {}).get('error')!r} "
                               f"panel={getattr(window, 'message', None) and window.message.text()!r}")

    try:
        event('stack_start', domains=dict(vehicle=vehicle, replica=replica, shadow=shadow))
        timings = stack.start(backend=True)
        event('stack_up', timings=timings, pids=stack.pids())
        QtWidgets.QMessageBox.question = answer_yes
        app = QtWidgets.QApplication([sys.argv[0]])
        bench = BenchMonitor(replica, vehicle, shadow)
        client = Client(shadow, 0xf0000001)
        window = Window(client, bench)
        window.show()
        def ready():
            st = client.status or {}
            return (time.monotonic() - client.receipt < 1. and st.get('isolation_verified')
                    and (st.get('evaluator') or {}).get('ready') and st.get('localization_fresh')
                    and st.get('map_available') and st.get('active_route') and window.start_button.isEnabled())
        pump(until=ready, what='panel ready (backend fresh, isolation verified, Start enabled)', timeout=90.)
        event('panel_ready')
        shot('ready')
        window.scenario.setCurrentIndex(window.scenario.findData('behind'))
        window.numbers['gap_m'].setValue(gap)
        event('scenario_configured', config=json.loads(json.dumps(window.config().__dict__)))
        window.start_button.click()
        event('start_clicked')
        pump(until=lambda: (client.status or {}).get('state') == 'RUNNING', what='generator running', timeout=20.)
        event('generator_running')
        pump(until=lambda: stack.coordinator().get('state') == 'STOPPING', what='STOPPING', timeout=60.)
        event('coordinator_stopping')
        pump(until=lambda: COORDINATOR_SOURCE in (stack.sources() or []), what='own source in gate', timeout=5.)
        event('coordinator_source_in_gate')
        shot('stopping')
        pump(until=lambda: (stack.ack().get('standstill') or {}).get('confirmed_under_own_stop'),
             what='standstill confirmed', timeout=30.)
        event('standstill_confirmed')
        pump(until=lambda: stack.coordinator().get('state') == 'WAITING_FOR_AMBULANCE', what='waiting', timeout=10.)
        event('waiting_for_ambulance')
        shot('stopped_waiting')
        pump(until=lambda: stack.coordinator().get('ambulance_has_passed') and
             stack.coordinator().get('release_checks_ready'), what='passed and ready', timeout=90.)
        event('ambulance_passed_release_checks_ready')
        shot('passed_awaiting_operator')
        pump(3.)
        assert COORDINATOR_SOURCE in stack.sources(), 'released without operator confirmation'
        window.confirm_button.click()
        event('operator_confirm_clicked')
        pump(until=lambda: COORDINATOR_SOURCE not in (stack.sources() or []), what='release', timeout=5.)
        event('coordinator_source_released')
        pump(until=lambda: (stack.speed() or 0.) > 1., what='ego moving', timeout=15.)
        event('ego_moving')
        pump(until=lambda: stack.coordinator().get('state') == 'IDLE', what='coordinator idle', timeout=20.)
        event('coordinator_idle')
        pump(8.)
        shot('resumed')
        event('demo_complete', describe=stack.describe())
    finally:
        try:
            if window:
                window.close()
            elif client:
                client.close()
            if bench and not window:
                bench.close()
        finally:
            stack.stop()
        logs = out / 'logs'
        bridge_answers = {}
        for key in ('yield', 'watchdog'):
            answers = []
            for path in sorted(logs.glob(f'bridge_{key}_*.jsonl')):
                if path.name.endswith('.vehicle.jsonl'):
                    continue
                answers += [dict(e, t_rel=round(e['t'] - (events[0]['wall'] if events else 0.) +
                                                (events[0]['t'] if events else 0.), 3))
                            for e in jsonl(path) if e.get('event') == 'answer']
            bridge_answers[key] = answers
        doc = dict(label='BENCH ONLY — NO PHYSICAL VEHICLE', events=events, dialogs=dialogs, bridge_answers=bridge_answers,
                   timeline=[dict(t=round(t - t0, 3), kind=k, value=v) for t, _, k, v in stack.timeline])
        (out / 'demo_timeline.json').write_text(json.dumps(doc, indent=1, default=str))
        if rows:
            with open(out / 'demo_samples.csv', 'w', newline='') as f:
                writer = csv.DictWriter(f, fieldnames=list(rows[0]))
                writer.writeheader()
                writer.writerows(rows)
        plant = [r for r in jsonl(logs / 'plant.jsonl') if 'mono' in r and 'speed' in r]
        (out / 'demo_plant_t0.json').write_text(json.dumps(dict(t0_mono=t0)))
    return events, rows, plant, bridge_answers, t0


def plot(out, events, rows, plant, bridge_answers, t0):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    ev = {e['event']: e['t'] for e in events}
    start = ev.get('start_clicked', 0.) - 5.
    end = max(r['t'] for r in rows)
    pl = [r for r in plant if start <= r['mono'] - t0 <= end]
    tp = [r['mono'] - t0 - start for r in pl]
    rs = [r for r in rows if r['t'] >= start]
    tr = [r['t'] - start for r in rs]
    marks = [(ev.get(k), lab) for k, lab in (('start_clicked', 'ambulance starts'),
                                            ('coordinator_source_in_gate', 'stop in gate'),
                                            ('standstill_confirmed', 'standstill confirmed'),
                                            ('ambulance_passed_release_checks_ready', 'passed'),
                                            ('operator_confirm_clicked', 'operator confirms')) if ev.get(k)]
    plt.rcParams.update({'font.size': 9, 'axes.edgecolor': INK2, 'axes.labelcolor': INK, 'xtick.color': INK2,
                         'ytick.color': INK2, 'axes.spines.top': False, 'axes.spines.right': False})
    fig, axes = plt.subplots(8, 1, figsize=(11, 17), sharex=True, gridspec_kw=dict(hspace=.45, top=.935))
    fig.patch.set_facecolor('white')
    fig.suptitle('BENCH ONLY — NO PHYSICAL VEHICLE: synthetic ambulance from behind, complete coordinator behind the '
                 'per-source stop bridges,\nreal Autoware vehicle_cmd_gate, simulated plant (isolated localhost domains)',
                 color=INK, fontsize=11, x=.06, ha='left')

    def frame(ax, title, unit):
        ax.set_title(title, loc='left', color=INK, fontsize=10)
        ax.set_ylabel(unit)
        ax.grid(axis='y', color=GRID, linewidth=.8)
        for t, lab in marks:
            ax.axvline(t - start, color=INK2, linewidth=.8, linestyle=(0, (3, 3)))

    ax = axes[0]
    ax.plot(tp, [r['speed'] for r in pl], color=BLUE, linewidth=2)
    frame(ax, 'Ego velocity (simulated plant)', 'm/s')
    for i, (t, lab) in enumerate(marks):
        ax.text(t - start + .3, .95 - .14 * (i % 2), lab, color=INK2, fontsize=8, va='top',
                transform=ax.get_xaxis_transform())
    ax = axes[1]
    ax.plot(tp, [r['a_cmd'] for r in pl], color=BLUE, linewidth=2, label='commanded (gate output)')
    ax.plot(tp, [r['a_sim'] for r in pl], color=ORANGE, linewidth=2, label='simulated (after 0.2 s actuator lag)')
    frame(ax, 'Commanded vs simulated acceleration', 'm/s²')
    ax.legend(loc='lower right', frameon=False)
    ax = axes[2]
    ax.plot(tr, [r['rel_long_m'] for r in rs], color=BLUE, linewidth=2)
    ax.axhline(0, color=INK2, linewidth=.8)
    frame(ax, 'Ambulance relative longitudinal distance (negative = behind the ego), generator', 'm')
    ax = axes[3]
    ax.plot(tr, [r['catchup_s'] for r in rs], color=BLUE, linewidth=2, label='generator catch-up time (ground truth)')
    if any(r['coord_tta_s'] is not None for r in rs):
        ax.plot(tr, [r['coord_tta_s'] for r in rs], color=ORANGE, linewidth=2, label='coordinator tta_s')
    else:
        ax.text(.01, .08, 'coordinator tta_s is null under hil_stop_only: pull-over is disabled, so relative motion '
                'is not evaluated', transform=ax.transAxes, color=INK2, fontsize=8)
    ax.axhline(15., color=INK2, linewidth=.8)
    ax.text(.99, 15., 'in-lane trigger 15 s', color=INK2, fontsize=8, ha='right', va='bottom',
            transform=ax.get_yaxis_transform())
    frame(ax, 'Time to arrival', 's')
    ax.legend(loc='upper right', frameon=False)
    ax = axes[4]
    ax.step(tr, [1 if r['coord_in_gate'] else 0 for r in rs], where='post', color=BLUE, linewidth=2,
            label='coordinator source in gate')
    ax.step(tr, [-.1 + (1 if r['watchdog_in_gate'] else 0) for r in rs], where='post', color=ORANGE, linewidth=2,
            label='supervisor (watchdog) source in gate (drawn 0.1 below)')
    ax.set_yticks([0, 1])
    ax.set_yticklabels(['no', 'yes'])
    frame(ax, 'Stop ownership in the real gate (vehicle-domain is_stopped)', '')
    ax.legend(loc='upper right', frameon=False)
    own = {'none': 0, 'awaiting': 1, 'confirmed': 2, 'not_applicable': 0}
    ax = axes[5]
    ax.step(tr, [own.get(r['ownership'], 0) if r['ownership'] else 0 for r in rs], where='post', color=BLUE, linewidth=2)
    ax.set_yticks([0, 1, 2])
    ax.set_yticklabels(['none', 'awaiting', 'confirmed'])
    frame(ax, 'Coordinator stop-ownership state (stop_acknowledgment.ownership_state)', '')
    ax = axes[6]
    ax.step(tr, [STATES.index(r['state']) if r['state'] in STATES else None for r in rs], where='post', color=BLUE,
            linewidth=2)
    ax.set_yticks(range(len(STATES)))
    ax.set_yticklabels(STATES)
    frame(ax, 'Coordinator state transitions', '')
    ax = axes[7]
    for key, color, label in (('yield', BLUE, 'coordinator bridge'), ('watchdog', ORANGE, 'supervisor bridge')):
        pts = [(a['t_rel'] - start, a['total_s'] * 1000.) for a in bridge_answers.get(key, [])
               if a.get('total_s') is not None and start <= a['t_rel'] <= end]
        if pts:
            ax.plot([p[0] for p in pts], [p[1] for p in pts], 'o', color=color, markersize=8,
                    markeredgecolor='white', markeredgewidth=2, label=f'{label}: request latency through bridge')
    armed = [r['t'] - start for r in rs if r['bridge_yield'] == 'ARMED' and r['bridge_watchdog'] == 'ARMED']
    ok = len(armed) == len(rs)
    ax.text(.01, .9, f"bridge health: both ARMED in {len(armed)}/{len(rs)} samples"
            f"{'' if ok else ' (NOT always)'}; relay gate trusted in "
            f"{sum(1 for r in rs if r['relay_trusted'])}/{len(rs)}", transform=ax.transAxes, color=INK, fontsize=8)
    ax.set_ylim(0, max(20., ax.get_ylim()[1]))
    frame(ax, 'Bridge latency (BRIDGE-R take -> gate answer relayed) and health', 'ms')
    ax.legend(loc='upper right', frameon=False)
    ax.set_xlabel('time since 5 s before the ambulance started (s)')
    fig.savefig(out / 'demo_plots.png', dpi=110, bbox_inches='tight')


def saved(out):
    """(events, rows, plant, bridge_answers, t0) read back from a finished run."""
    doc = json.loads((out / 'demo_timeline.json').read_text())

    def value(text):
        if text in ('', None):
            return None
        if text in ('True', 'False'):
            return text == 'True'
        try:
            return float(text)
        except ValueError:
            return text
    with open(out / 'demo_samples.csv', newline='') as f:
        rows = [{k: value(v) for k, v in r.items()} for r in csv.DictReader(f)]
    from vehicle_test_tools.bench_stack import jsonl
    plant = [r for r in jsonl(out / 'logs' / 'plant.jsonl') if 'mono' in r and 'speed' in r]
    t0 = json.loads((out / 'demo_plant_t0.json').read_text())['t0_mono']
    return doc['events'], rows, plant, doc['bridge_answers'], t0


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--out', required=True)
    parser.add_argument('--gap', type=float, default=250.)
    parser.add_argument('--vehicle-domain', type=int, default=143)
    parser.add_argument('--replica-domain', type=int, default=144)
    parser.add_argument('--shadow-domain', type=int, default=145)
    parser.add_argument('--replot', action='store_true',
                        help='redraw demo_plots.png from the files of an earlier run in --out; starts nothing')
    o = parser.parse_args()
    out = Path(o.out)
    if o.replot:
        result = saved(out)
    else:
        result = run(out, o.gap, o.vehicle_domain, o.replica_domain, o.shadow_domain)
    if any(e['event'] == 'demo_complete' for e in result[0]):
        plot(out, *result)
    print(f'[demo] written to {out}', flush=True)


if __name__ == '__main__':
    main()
