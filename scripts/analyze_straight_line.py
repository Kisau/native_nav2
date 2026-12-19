#!/usr/bin/env python3
"""Explicit-window extension of analyze_navigation_data; no ROS or resampling.
All selection/command timing is recorder receive time. Source time is used only
for bounded AMCL/odom heading-increment pairing. Output must be a NEW directory.
"""
import argparse
from bisect import bisect_right
import csv
import hashlib
import json
import math
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from analyze_navigation_data import segment_error


def wrap(x):
    return math.atan2(math.sin(x), math.cos(x))


def read_rows(path):
    rows = []
    for r in csv.DictReader(Path(path).open()):
        rows.append(dict(t=float(r['receive_time']),
                         s=float(r['source_time']) if r['source_time'] else None,
                         event=r['event'], frame=r['frame'], d=json.loads(r['data'])))
    if any(b['t'] < a['t'] for a, b in zip(rows, rows[1:])):
        raise ValueError('Receive clock moved backwards; split this recording first')
    return rows


def tasks(rows):
    result = {}
    for r in rows:
        if r['event'] == 'task_start':
            result[r['d']['goal_id']] = dict(start=r['t'])
        elif r['event'] == 'task_result':
            result.setdefault(r['d']['goal_id'], {}).update(end=r['t'], status=r['d']['status'])
    return result


def preceding(rows, t, age, key='t'):
    # No interpolation, no future samples. Callers supply rows sorted by key.
    i = bisect_right([r[key] for r in rows], t) - 1
    return rows[i] if i >= 0 and 0 <= t - rows[i][key] <= age else None


def switches(rows, threshold, gap):
    previous = None
    last_time = None
    result = []
    for r in rows:
        if last_time is not None and r['t'] - last_time > gap:
            previous = None
        last_time = r['t']
        w = r['d']['w']
        if abs(w) <= threshold:
            continue
        sign = 1 if w > 0 else -1
        if previous is not None and sign != previous:
            result.append(dict(time=r['t'], sign=sign))
        previous = sign
    return result


def small_command_holds(commands, odom, threshold):
    """Report observed feedback during small constant command plateaus; not deadband."""
    blocks = []; block = []
    for r in commands:
        if block and (r['t']-block[-1]['t'] > .15 or
                      abs(r['d']['w']-block[-1]['d']['w']) > 1e-6 or
                      abs(r['d']['v']-block[-1]['d']['v']) > 1e-6):
            blocks.append(block); block = []
        block.append(r)
    if block: blocks.append(block)
    result = []
    for block in blocks:
        start, end = block[0]['t'], block[-1]['t']
        command = block[0]['d']['w']
        if not (0 < abs(command) <= .1 + 1e-9 and end-start >= .3):
            continue
        samples = [r for r in odom if start+.2 <= r['t'] <= end]
        if not samples:
            continue
        result.append(dict(start=start, end=end, command_w=command,
                           observed_hold_s=end-start, settle_exclusion_s=.2,
                           odom_samples=len(samples),
                           odom_w_median=float(np.median([r['d']['w'] for r in samples])),
                           odom_abs_w_max=max(abs(r['d']['w']) for r in samples),
                           low_response_samples=sum(abs(r['d']['w']) <= threshold for r in samples),
                           max_receive_gap_s=max([b['t']-a['t'] for a,b in zip(samples,samples[1:])] or [0])))
    return result


def signed_error(point, path):
    a = np.array(path[:-1], dtype=float)
    d = np.diff(np.array(path, dtype=float), axis=0)
    good = np.sum(d*d, axis=1) > 1e-12
    a, d = a[good], d[good]
    if not len(a):
        return None
    v = np.array(point) - a
    u = np.clip(np.sum(v*d, axis=1)/np.sum(d*d, axis=1), 0, 1)
    k = np.argmin(np.linalg.norm(v-u[:, None]*d, axis=1))
    cross = d[k, 0]*v[k, 1] - d[k, 1]*v[k, 0]
    return dict(signed=float(np.sign(cross)*segment_error(point, path)),
                tangent=float(math.atan2(d[k, 1], d[k, 0])))


def summary(values):
    return dict(count=len(values), min=float(min(values)) if values else None,
                median=float(np.median(values)) if values else None,
                max=float(max(values)) if values else None)


def analyze(csv_path, start, end, output, reason, threshold=.02, gap=.3,
            pair_age=.075, correction_threshold=.02):
    if not end > start or threshold < 0 or gap <= 0 or pair_age <= 0:
        raise ValueError('Invalid interval/threshold')
    rows = read_rows(csv_path)
    active = [(k, v) for k, v in tasks(rows).items()
              if v.get('start', float('inf')) < start < end < v.get('end', -1)]
    if len(active) != 1:
        raise ValueError('Window must be strictly inside one recorded task start/result')
    goal_id, task = active[0]
    selected = [r for r in rows if start <= r['t'] <= end]
    data = {e: [r for r in selected if r['event'] == e] for e in
            ('nav_cmd', 'relay_cmd', 'odom', 'amcl', 'diagnostic')}
    if any(len(v) < 2 for v in data.values()):
        raise ValueError('Insufficient command/pose/diagnostic samples')
    if any(r['frame'] != 'map' for r in data['amcl']) or any(r['frame'] != 'odom' for r in data['odom']):
        raise ValueError('Unexpected frame; do not compare positions across frames')
    if any(r['d']['v'] <= .1 for r in data['nav_cmd']):
        raise ValueError('Window contains startup, rotation or slow/stop commands (v <= 0.1)')
    diagnostics = data['diagnostic']
    if any(r['d'].get('stop_reason') != 'clear' or r['d'].get('limited') or
           r['d'].get('speed_limited') or r['d'].get('reverse_blocked') for r in diagnostics):
        raise ValueError('Window contains a Relay stop/limit; choose an uncontaminated middle segment')
    for event in ('nav_cmd', 'relay_cmd', 'odom', 'amcl', 'diagnostic'):
        if data[event][0]['t'] - start > 1 or end - data[event][-1]['t'] > 1:
            raise ValueError('Window edge missing data: '+event)
    # Only plans received within this task, never a previous goal's final plan.
    plans = [r for r in rows if r['event'] == 'global_path' and
             task['start'] <= r['t'] <= end and r['frame'] == 'map']
    errors = []
    for r in data['amcl']:
        plan = preceding(plans, r['t'], float('inf'))
        if plan is None or len(plan['d']['points']) < 2:
            continue
        error = signed_error([r['d']['x'], r['d']['y']], plan['d']['points'])
        if error:
            errors.append(dict(t=r['t'], plan_receive=plan['t'], **error))
    if not errors:
        raise ValueError('No valid map-frame plan in the selected task')
    tangent = np.unwrap([e['tangent'] for e in errors])
    if np.ptp(tangent) > math.radians(20):
        raise ValueError('Local plan tangent changes over 20 degrees; exclude the corner')
    distance = sum(math.hypot(b['d']['x']-a['d']['x'], b['d']['y']-a['d']['y'])
                   for a, b in zip(data['odom'], data['odom'][1:]) if b['t']-a['t'] <= gap)
    nav_switch = switches(data['nav_cmd'], threshold, gap)
    relay_switch = switches(data['relay_cmd'], threshold, gap)
    # Observations following each reversal, bounded by next reversal/1 second.
    # These are not identified actuator delay measurements in a closed loop.
    reversal = []
    for i, sw in enumerate(relay_switch):
        limit = min(end, sw['time']+1, relay_switch[i+1]['time'] if i+1 < len(relay_switch) else end)
        obs = [r for r in data['odom'] if sw['time'] <= r['t'] < limit]
        contiguous = []
        last = sw['time']
        for r in obs:
            if r['t']-last > gap:
                break
            contiguous.append(r); last = r['t']
        same = next((r for r in contiguous if sw['sign']*r['d']['w'] > threshold), None)
        opposite = [r for r in contiguous if sw['sign']*r['d']['w'] < -threshold and
                    (same is None or r['t'] < same['t'])]
        reversal.append(dict(**sw, first_same_sign_observation_s=same['t']-sw['time'] if same else None,
                             old_direction_samples_before_match=len(opposite), samples=len(contiguous),
                             censored=same is None))
    # Pair source stamps without interpolation and never bridge stale data.
    odom_source = [r for r in rows if r['event'] == 'odom' and r['s'] is not None]
    if any(b['s'] <= a['s'] for a, b in zip(odom_source, odom_source[1:])):
        raise ValueError('Non-increasing odom source stamps; cannot pair heading increments')
    pairs = []
    for r in data['amcl']:
        o = preceding(odom_source, r['s'], pair_age, 's') if r['s'] is not None else None
        if o:
            pairs.append((r, o))
    corrections = []
    for (a, oa), (b, ob) in zip(pairs, pairs[1:]):
        if not 0 < b['s']-a['s'] <= .6:
            continue
        residual = wrap(wrap(b['d']['yaw']-a['d']['yaw'])-wrap(ob['d']['yaw']-oa['d']['yaw']))
        nearest = min(nav_switch, key=lambda s: abs(s['time']-b['t'])) if nav_switch else None
        corrections.append(dict(t=b['t'], source_start=a['s'], source_end=b['s'],
                                increment_residual_rad=residual,
                                nearest_switch_minus_amcl_receive_s=nearest['time']-b['t'] if nearest else None,
                                pair_age_s=b['s']-ob['s']))
    timing = {}
    for event, items in data.items():
        intervals = np.diff([r['t'] for r in items])
        timing[event] = dict(samples=len(items), max_receive_gap_s=float(max(intervals)),
                             receive_gaps_over_limit=int(sum(intervals > gap)),
                             source_to_receive_s=summary([r['t']-r['s'] for r in items if r['s'] is not None]))
    small = []
    for r in data['odom']:
        cmd = preceding(data['relay_cmd'], r['t'], .1)
        if cmd and 0 < abs(cmd['d']['w']) <= .1 + 1e-9:
            small.append(abs(r['d']['w']))
    mismatch = sum(abs(r['d']['raw_w']-r['d']['output_w']) > 1e-6 or
                   abs(r['d']['raw_v']-r['d']['output_v']) > 1e-6 for r in diagnostics)
    input_path = Path(csv_path)
    snapshots = {p.name: hashlib.sha256(p.read_bytes()).hexdigest()
                 for p in input_path.parent.glob('*file.yaml')}
    metrics = dict(selection=dict(start_receive=start, end_receive=end, duration_s=end-start,
                                   reason=reason, goal_id=goal_id, task=task,
                                   first_amcl=data['amcl'][0]['d'], last_amcl=data['amcl'][-1]['d']),
                   analysis_implementation=dict(sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(), numpy_version=np.__version__, matplotlib_version=matplotlib.__version__),
                   input_csv=str(input_path.resolve()), input_sha256=hashlib.sha256(input_path.read_bytes()).hexdigest(),
                   parameter_snapshot_sha256=snapshots, time_axis='recorder ROS receive clock; Twist has no header',
                   switch_threshold_rad_s=threshold, gap_limit_s=gap, source_pair_max_age_s=pair_age,
                   odom_estimated_length_m=distance, nav_switches=len(nav_switch), relay_switches=len(relay_switch),
                   nav_switches_per_m=len(nav_switch)/distance if distance and not timing['odom']['receive_gaps_over_limit'] else None,
                   length_complete=not bool(timing['odom']['receive_gaps_over_limit']),
                   relay_diagnostic_command_mismatch_count=mismatch,
                   nav_angular_std=float(np.std([r['d']['w'] for r in data['nav_cmd']])),
                   cross_track_rmse_m=float(np.sqrt(np.mean([e['signed']**2 for e in errors]))),
                   cross_track_samples=len(errors), missing_plan_samples=len(data['amcl'])-len(errors),
                   local_plan_tangent_range_rad=float(np.ptp(tangent)), timing=timing,
                   reversal_observations=reversal, identified_actuator_delay_s=None, identified_deadband_rad_s=None,
                   small_command_observations=dict(command_band_rad_s=[0, .1], samples=len(small),
                       odom_abs_w=summary(small), below_switch_threshold=sum(w <= threshold for w in small)),
                   heading_increment_residual_abs_rad=summary([abs(c['increment_residual_rad']) for c in corrections]),
                   amcl_odom_source_pairs=len(pairs), amcl_missing_source_pairs=len(data['amcl'])-len(pairs),
                   small_command_holds=small_command_holds(data['relay_cmd'], data['odom'], threshold),
                   correction_threshold_rad=correction_threshold,
                   correction_proxy_events=[c for c in corrections if abs(c['increment_residual_rad']) >= correction_threshold])
    out = Path(output); out.mkdir(parents=True, exist_ok=False)
    (out/'metrics.json').write_text(json.dumps(metrics, indent=2, ensure_ascii=False, allow_nan=False))
    for name, items in [('reversal_observations', reversal), ('heading_increment_residuals', corrections), ('cross_track', errors), ('small_command_holds', metrics['small_command_holds'])]:
        if items:
            with (out/(name+'.csv')).open('w', newline='') as f:
                w = csv.DictWriter(f, fieldnames=list(items[0])); w.writeheader(); w.writerows(items)
    def finish(fig, name):
        for ax in fig.axes:
            ax.grid(alpha=.3); ax.legend(loc='best'); ax.set_xlabel('Receive time from window start (s)')
        fig.tight_layout(); fig.savefig(out/(name+'.png'), dpi=150); plt.close(fig)
    # Scatter deliberately exposes gaps: no resampling, interpolation, or gap-spanning lines.
    fig, axes = plt.subplots(3, 1, sharex=True, figsize=(12, 8))
    for event in ('nav_cmd', 'relay_cmd', 'odom'):
        rs = data[event]
        for ax, key in zip(axes, ('w', 'v')):
            ax.scatter([r['t']-start for r in rs], [r['d'][key] for r in rs], s=7, label=event)
    axes[0].set_ylabel('Angular (rad/s)'); axes[1].set_ylabel('Linear (m/s)')
    for key in ('safety_stopped', 'limited', 'reverse_blocked'):
        axes[2].scatter([r['t']-start for r in diagnostics], [int(bool(r['d'].get(key))) for r in diagnostics], s=10, label=key)
    axes[2].set_ylabel('Relay flags'); finish(fig, 'command_response')
    fig, axes = plt.subplots(2, 1, sharex=True, figsize=(12, 7))
    for event in ('amcl', 'odom'):
        rs = data[event]; chunks = []; chunk = []
        for r in rs:
            if chunk and r['t']-chunk[-1]['t'] > (1 if event == 'amcl' else gap):
                chunks.append(chunk); chunk = []
            chunk.append(r)
        chunks.append(chunk)
        for j, chunk in enumerate(chunks):
            y = np.unwrap([r['d']['yaw'] for r in chunk]); y -= y[0]
            axes[0].scatter([r['t']-start for r in chunk], y, s=8, label=event+' relative yaw / chunk '+str(j))
    axes[0].set_ylabel('Relative heading (rad)')
    axes[1].scatter([c['t']-start for c in corrections], [c['increment_residual_rad'] for c in corrections], s=10, label='AMCL minus odom heading INCREMENTS (proxy)')
    for sw in nav_switch:
        axes[1].axvline(sw['time']-start, color='gray', alpha=.3)
    axes[1].set_ylabel('Increment residual (rad)'); finish(fig, 'heading_changes')
    fig, ax = plt.subplots(figsize=(12, 4))
    ax.scatter([e['t']-start for e in errors], [e['signed'] for e in errors], s=12, label='AMCL to current task latest received map plan (left positive)')
    ax.set_ylabel('Estimated cross-track (m)'); finish(fig, 'straight_error')
    old = sum(r['old_direction_samples_before_match'] > 0 for r in reversal)
    text = f'''# 直線命令／回授診斷

接收時間窗 `{start:.9f}`～`{end:.9f}`；{end-start:.3f} 秒。選取依據：{reason}。
任務 `{goal_id}`，結果狀態 {task.get('status')}；窗口嚴格位於開始／結束之間。
窗口內 Nav2 v > 0.1 m/s，Relay 診斷無停止／限幅；有效路徑局部切線跨度 {np.ptp(tangent):.4f} rad。

- odom 估計行駛長度 {distance:.3f} m；不是實體真值，跨缺口距離不累加。
- 排除 |w| ≤ {threshold} rad/s：Nav2 {len(nav_switch)} 次、Relay {len(relay_switch)} 次切換；Nav2 每公尺 {metrics['nav_switches_per_m']} 次（odom 有缺口時不計算）。
- 同筆 Relay 診斷的 raw/output v、w 不一致 {mismatch}/{len(diagnostics)} 筆。不同 topic 的接收時序不可當作同時採樣。
- {len(reversal)} 次 Relay 反向中，{old} 次在首次同向 odom 前仍觀察到舊方向回授。逐次時序見 reversal_observations.csv；這是接收時間觀察，不是已辨識的馬達延遲。
- 小命令 0 < |w| ≤ 0.1 的對應 odom 樣本 {len(small)} 筆，其中 |odom w| ≤ {threshold} 有 {sum(w <= threshold for w in small)} 筆。未控制命令持續時間／前一狀態，不能據此宣稱死區。
- 另列 {len(metrics['small_command_holds'])} 段固定小角速度持續至少 0.3 秒的觀察（small_command_holds.csv，略過前 0.2 秒，門檻是分析規則而非底盤已穩定的證明）；可檢查低反應是否重複。
- AMCL／odom 航向增量以來源時間向前配對，最大差 {pair_age} 秒，成功 {len(pairs)}/{len(data['amcl'])} 筆；不插值。增量差絕對值摘要 {metrics['heading_increment_residual_abs_rad']}；增量差 ≥ {correction_threshold} rad 的事件 {len(metrics['correction_proxy_events'])} 筆。
- 橫向誤差 RMSE {metrics['cross_track_rmse_m']:.4f} m，使用同一 map 座標系下該任務最近已收到的 global plan；不是實體誤差。

## 判讀限制與下一步

來源時間與接收時間分開列於 metrics.json。Twist 無 header；舊 odom stamp 是 Bridge 在主機處理 UART 回授時標記，沒有 MCU 採樣／命令實際送達時間。
AMCL 航向增量減 odom 航向增量只表示估計間相對修正的代理量；不同 frame 的位置沒有相減。航向使用 wrap/unwrap 處理 ±π。
灰色線為 Nav2 反向接收時間；事件表列出最近切換相對 AMCL 接收的時間差，正值代表切換接收較晚。AMCL 更新涵蓋一段來源時間，沒有 TF／DWB 決策輸入記錄，不能斷言定位修正觸發切換。
圖只畫原始樣本，不補資料；缺口、來源至接收差與配對失敗均列在 metrics.json。閉迴路反覆調整且無獨立車體量測，底盤延遲／死區保持 null。
下一步固定原參數、同一路線做三次單目標測試，保存 Bridge／有效參數、TF／scan／rosout bag 與同步影片，再檢查命令—回授—定位順序。本分析不套用導航參數變更。
'''
    (out/'report_zh.md').write_text(text)
    return metrics


def suggested_windows(rows):
    """Preview only: longest forward-command block per task, trim 2 s at each end.
    Does not assert physical straightness; final analyze still validates evidence.
    """
    result = []
    for goal, task in tasks(rows).items():
        if 'start' not in task or 'end' not in task:
            continue
        blocks = []; block = []
        for r in rows:
            if r['event'] != 'nav_cmd' or not task['start'] <= r['t'] <= task['end']:
                continue
            if r['d']['v'] <= .1 or (block and r['t']-block[-1]['t'] > .3):
                if block: blocks.append(block)
                block = []
            if r['d']['v'] > .1: block.append(r)
        if block: blocks.append(block)
        if blocks:
            b = max(blocks, key=lambda b: b[-1]['t']-b[0]['t'])
            if b[-1]['t']-b[0]['t'] > 4:
                result.append(dict(goal_id=goal, suggested_start=b[0]['t']+2,
                                   suggested_end=b[-1]['t']-2,
                                   warning='Preview only: verify path, video, localization and startup/end rotation exclusions'))
    return result


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('csv'); p.add_argument('--list-tasks', action='store_true')
    p.add_argument('--suggest-windows', action='store_true')
    p.add_argument('--start', type=float); p.add_argument('--end', type=float)
    p.add_argument('--output'); p.add_argument('--reason')
    p.add_argument('--switch-threshold', type=float, default=.02)
    p.add_argument('--gap-limit', type=float, default=.3)
    p.add_argument('--pair-age', type=float, default=.075)
    args = p.parse_args()
    if args.suggest_windows:
        print(json.dumps(suggested_windows(read_rows(args.csv)), indent=2)); return
    if args.list_tasks:
        print(json.dumps(tasks(read_rows(args.csv)), indent=2)); return
    if any(x is None for x in (args.start, args.end, args.output, args.reason)):
        p.error('--start --end --output --reason are required (receive epoch seconds)')
    m = analyze(args.csv, args.start, args.end, args.output, args.reason,
                args.switch_threshold, args.gap_limit, args.pair_age)
    print(json.dumps({k: m[k] for k in ('nav_switches', 'relay_switches', 'odom_estimated_length_m', 'cross_track_rmse_m')}, indent=2))

if __name__ == '__main__':
    main()
