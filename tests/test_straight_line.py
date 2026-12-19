"""Offline diagnosis regression tests: frame/time boundaries and missing evidence."""
import csv
import importlib.util
import json
import math
from pathlib import Path
import sys
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
from analyze_straight_line import analyze, preceding, signed_error, switches, wrap


def test_no_future_or_stale_pair():
    rows = [dict(s=1., t=1.), dict(s=2., t=2.)]
    assert preceding(rows, .9, .1, 's') is None
    assert preceding(rows, 1.2, .1, 's') is None
    assert preceding(rows, 1.05, .1, 's') is rows[0]


def test_switch_threshold_and_missing_gap():
    rows = [dict(t=t, d={'w': w}) for t, w in [(0, .1), (.1, -.001), (.2, -.1), (2, .1)]]
    assert len(switches(rows, .02, .3)) == 1
    assert len(switches(rows, .0001, .3)) == 1
    assert switches(rows, .2, .3) == []


def test_wrapped_yaw_and_path_sign():
    assert abs(wrap(-math.pi+.01-(math.pi-.01))-.02) < 1e-9
    assert signed_error([.5, .2], [[0,0],[1,0]])['signed'] == pytest.approx(.2)
    assert signed_error([.5, -.2], [[0,0],[1,0]])['signed'] == pytest.approx(-.2)
    assert signed_error([.5, .2], [[0,0],[0,0],[1,0]])['signed'] == pytest.approx(.2)


def fixture_csv(path, stop=False, frame='map', plan_time=.1, gap=False):
    rows = []
    def add(t, event, d, f='', source=''):
        rows.append(dict(receive_time=t, source_time=source, event=event, frame=f, data=json.dumps(d)))
    add(0, 'task_start', {'goal_id':'a'})
    add(8, 'task_result', {'goal_id':'a', 'status':4})
    add(plan_time, 'global_path', {'points':[[0,0],[10,0]]}, 'map')
    add(3, 'global_path', {'points':[[0,.1],[10,.1]]}, 'map')
    for i in range(1, 140):
        t = i*.05
        if gap and 2 < t < 3:
            continue
        for event in ('nav_cmd','relay_cmd'):
            add(t,event,dict(v=.3,w=.1 if t < 3 else -.1))
        add(t,'odom',dict(x=t*.3,y=0,yaw=wrap(3.13+.01*t),v=.3,w=.01),'odom',t-.005)
        if i % 4 == 0:
            add(t, 'amcl', dict(x=t*.3,y=.2,yaw=wrap(1+.01*t),covariance=[0]*36),frame,t-.005)
            add(t, 'diagnostic', dict(raw_v=.3,output_v=.3,raw_w=.1,output_w=.1,
                stop_reason='surrounding_obstacle' if stop else 'clear',limited=False))
    with path.open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=['receive_time','source_time','event','frame','data'])
        w.writeheader(); w.writerows(sorted(rows,key=lambda r:r['receive_time']))


def test_window_current_plan_and_no_overwrite(tmp_path):
    path=tmp_path/'events.csv';fixture_csv(path)
    out=tmp_path/'analysis'
    m=analyze(path,1.,5.,out,'synthetic straight')
    assert m['nav_switches']==1
    assert m['amcl_missing_source_pairs']==0
    assert m['heading_increment_residual_abs_rad']['max'] < 1e-12
    assert m['identified_actuator_delay_s'] is None
    errors=list(csv.DictReader((out/'cross_track.csv').open()))
    assert float(errors[0]['signed'])==pytest.approx(.2)
    assert float(errors[-1]['signed'])==pytest.approx(.1)
    assert (out/'command_response.png').is_file()
    with pytest.raises(FileExistsError): analyze(path,1.,5.,out,'repeat')


@pytest.mark.parametrize('kwargs,match', [({'stop':True},'Relay stop'),({'frame':'odom'},'Unexpected frame'),({'plan_time':-1},'No valid')])
def test_reject_invalid_evidence(tmp_path, kwargs, match):
    path=tmp_path/'events.csv';fixture_csv(path,**kwargs)
    end=2.9 if kwargs.get('plan_time') else 5.
    with pytest.raises(ValueError,match=match): analyze(path,1.,end,tmp_path/'out','invalid')


def test_reject_task_boundary(tmp_path):
    path=tmp_path/'events.csv';fixture_csv(path)
    with pytest.raises(ValueError,match='strictly inside'): analyze(path,0.,5.,tmp_path/'out','invalid')


def test_missing_data_is_reported(tmp_path):
    path=tmp_path/'events.csv';fixture_csv(path,gap=True)
    m=analyze(path,1.,5.,tmp_path/'out','gap fixture')
    assert m['timing']['odom']['receive_gaps_over_limit']==1
    assert m['identified_deadband_rad_s'] is None


def test_saved_bridge_and_bt_inputs(tmp_path):
    from u_corridor_nav2.record_navigation_data import snapshot_inputs
    source=tmp_path/'bridge.yaml'; source.write_text('wheeltec_uart_bridge: {ros__parameters: {max_angular_z: 0.3}}')
    bt=tmp_path/'tree.xml'; bt.write_text('<root/>')
    out=tmp_path/'run';out.mkdir()
    snapshot_inputs(out,dict(params_file='',map_file='',bridge_params=str(source),bt_xml=str(bt)))
    assert (out/'bridge_params.yaml').read_bytes()==source.read_bytes()
    assert (out/'bt_xml.xml').read_bytes()==bt.read_bytes()


def test_window_suggestion_excludes_short_and_stationary_commands(tmp_path):
    from analyze_straight_line import read_rows, suggested_windows
    path=tmp_path/'events.csv';fixture_csv(path)
    windows=suggested_windows(read_rows(path))
    assert len(windows)==1
    assert windows[0]['suggested_start'] > 2
    assert windows[0]['suggested_end'] < 5


def test_small_command_hold_excludes_short_pulses():
    from analyze_straight_line import small_command_holds
    commands=[dict(t=i*.05,d=dict(v=.3,w=.033)) for i in range(12)]
    odom=[dict(t=i*.05,d=dict(w=0.)) for i in range(12)]
    holds=small_command_holds(commands,odom,.02)
    assert len(holds)==1 and holds[0]['low_response_samples']==holds[0]['odom_samples']
    assert small_command_holds(commands[:4],odom,.02)==[]
