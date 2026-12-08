#!/usr/bin/env python3
"""Read-only dual-controller Pico capture, SVG scatter plots and diagnostics."""
import argparse
import csv
import html
import json
import math
from pathlib import Path
import signal
import statistics
import time

HANDS = ('left', 'right')
AXES = ('x', 'y', 'z', 'qx', 'qy', 'qz', 'qw')
FIELDS = ['wall_ns', 't', 'poll_ms', 'read_ms', 'sdk_ns', 'sdk_after_ns', 'error']
FIELDS += [h+'_'+a for h in HANDS for a in AXES]


def stats(v):
    v = sorted(x for x in v if math.isfinite(x))
    if not v:
        return None
    return dict(count=len(v), median=statistics.median(v),
                p95=v[round((len(v)-1)*.95)], p99=v[round((len(v)-1)*.99)], max=v[-1])


def plot(path, title, series, xunit='Time (s)', yunit='Value', thresholds=(), equal=False):
    pts = [(x,y) for _, data, _ in series for x,y in data if math.isfinite(x) and math.isfinite(y)]
    pts = pts or [(0.,0.), (1.,1.)]
    xmin,xmax = min(x for x,y in pts), max(x for x,y in pts)
    ymin,ymax = min(y for x,y in pts), max(y for x,y in pts)
    if xmin == xmax:
        xmax += 1
    if ymin == ymax:
        ymax += 1
    for threshold in thresholds:
        ymin,ymax = min(ymin,threshold),max(ymax,threshold)
    if equal:
        # Same metres/pixel on both axes, preserving trajectory geometry.
        span = max((xmax-xmin)/950,(ymax-ymin)/350)
        cx,cy = (xmin+xmax)/2,(ymin+ymax)/2
        xmin,xmax,ymin,ymax = cx-span*475,cx+span*475,cy-span*175,cy+span*175
    pad = (ymax-ymin)*.05
    ymin,ymax = ymin-pad,ymax+pad
    if equal:
        cx = (xmin+xmax)/2
        half = (ymax-ymin)/350*475
        xmin,xmax = cx-half,cx+half
    def xy(x,y):
        return f'{90+(x-xmin)/(xmax-xmin)*950:.2f},{415-(y-ymin)/(ymax-ymin)*350:.2f}'
    s = ['<svg xmlns="http://www.w3.org/2000/svg" width="1100" height="500" viewBox="0 0 1100 500">',
         '<rect width="100%" height="100%" fill="white"/><g font-family="sans-serif" font-size="13">',
         f'<text x="90" y="26" font-size="19">{html.escape(title)}</text>']
    for i in range(6):
        x,y = 90+i*190,65+i*70
        s += [f'<path d="M{x},65 v350 M90,{y} h950" stroke="#ddd"/>',
              f'<text x="{x}" y="440" text-anchor="middle">{xmin+(xmax-xmin)*i/5:.3g}</text>',
              f'<text x="80" y="{y+4}" text-anchor="end">{ymax-(ymax-ymin)*i/5:.3g}</text>']
    for k,(label,data,color) in enumerate(series):
        circles = []
        for j,(x,y) in enumerate(data):
            if not math.isfinite(x) or not math.isfinite(y):
                continue
            px,py = xy(x,y).split(',')
            # Keep every observed frame; never downsample away an outlier.
            circles.append(f'<circle cx="{px}" cy="{py}" r="1.8"><title>{html.escape(label)}: x={x:.6g}, y={y:.6g}</title></circle>')
        s += [f'<g fill="{color}" opacity=".65">{"".join(circles)}</g>',
              f'<text x="{90+k*190}" y="50" fill="{color}">{html.escape(label)}</text>']
    for threshold in thresholds:
        _,py = xy(xmin,threshold).split(',')
        s.append(f'<path d="M90,{py} h950" stroke="#d33" stroke-dasharray="6 4"/><text x="1040" y="{float(py)-5}" text-anchor="end" fill="#d33">threshold {threshold:g}</text>')
    if not any(data for _,data,_ in series):
        s.append('<text x="400" y="240" fill="#c33" font-size="22">NO VALID DATA / 无有效帧</text>')
    s += [f'<text x="570" y="480" text-anchor="middle">{html.escape(xunit)}</text>',
          f'<text x="15" y="235" transform="rotate(-90 15 235)">{html.escape(yunit)}</text>', '</g></svg>']
    path.write_text('\n'.join(s))


def record(a):
    import xrobotoolkit_sdk as sdk
    stopped = False
    def stop(signum,frame):
        nonlocal stopped
        stopped = True
    signal.signal(signal.SIGINT,stop)
    signal.signal(signal.SIGTERM,stop)
    (a.out/'metadata.json').write_text(json.dumps(dict(start=time.strftime('%Y-%m-%dT%H:%M:%S%z'),
        hz=a.hz, duration=a.duration, sdk=sdk.__file__, note='Read only, no ROS, SDK cache polling'),indent=2))
    sdk.init()
    count = 0
    try:
        start = previous = deadline = time.monotonic()
        with (a.out/'samples.csv').open('w',newline='') as f:
            w = csv.DictWriter(f,fieldnames=FIELDS)
            w.writeheader()
            while not stopped and time.monotonic()-start<a.duration:
                now = time.monotonic()
                r = dict(wall_ns=time.time_ns(),t=now-start,poll_ms=(now-previous)*1000,error='')
                previous = now
                try:
                    r['sdk_ns'] = int(sdk.get_time_stamp_ns())
                    for h,get in zip(HANDS,(sdk.get_left_controller_pose,sdk.get_right_controller_pose)):
                        p = list(get())
                        if len(p)!=7:
                            raise ValueError('Invalid pose length')
                        r.update(zip([h+'_'+x for x in AXES],p))
                    r['sdk_after_ns'] = int(sdk.get_time_stamp_ns())
                except Exception as exc:
                    r['error'] = str(exc)
                r['read_ms'] = (time.monotonic()-now)*1000
                w.writerow(r)
                count += 1
                if count % max(1,round(a.hz))==0:
                    f.flush()
                deadline += 1/a.hz
                delay = deadline-time.monotonic()
                if delay>0:
                    time.sleep(delay)
                else:
                    deadline = time.monotonic()
    finally:
        sdk.close()
    print('Recorded',count,'polls',flush=True)
    return a.out/'samples.csv'


def analyze(path,a):
    with path.open(newline='') as f:
        rows = list(csv.DictReader(f))
    if not rows:
        raise ValueError('Empty CSV')
    events,frames,arrival,source,lag,freshness = [],[],[],[],[],[]
    def event(kind,hand,start,end,value):
        events.append(dict(kind=kind,hand=hand,start_s=start,end_s=end,value=value))
    last,last_t = None,None
    anchor_ns = anchor_t = None
    baseline = None
    lag_high = False
    zero = mixed = errors = 0
    for r in rows:
        t = float(r['t'])
        if r['error']:
            errors += 1
            continue
        ns = int(r['sdk_ns'])
        if ns<=0:
            zero += 1
            continue
        if ns!=int(r['sdk_after_ns']):
            mixed += 1
            continue
        freshness.append((t,(t-last_t)*1000 if ns==last and last_t is not None else 0.))
        if ns==last:
            continue
        if last is not None:
            dt,recv = (ns-last)/1e6,(t-last_t)*1000
            source.append((t,dt))
            arrival.append((t,recv))
            if recv>=a.stale_ms:
                event('timestamp_stale','all',last_t,t,recv)
            if recv>a.gap_ms:
                event('arrival_gap','all',last_t,t,recv)
            if dt<=0:
                event('timestamp_reset','all',last_t,t,dt)
            elif dt>a.gap_ms:
                event('source_gap_candidate','all',last_t,t,dt)
            # Fast source-time progress after a pause is a catch-up candidate,
            # not proof that every buffered packet was delivered.
            if dt>0 and recv<dt*.5 and dt-recv>=10:
                event('catch_up_candidate','all',last_t,t,dt-recv)
            if dt<=0:
                anchor_ns = anchor_t = baseline = None
                lag_high = False
        if anchor_ns is None:
            anchor_ns,anchor_t = ns,t
        relative = (t-anchor_t)*1000-(ns-anchor_ns)/1e6
        baseline = relative if baseline is None else min(baseline,relative)
        relative -= baseline
        lag.append((t,relative))
        if relative>=a.stale_ms and not lag_high:
            event('relative_delay_growth_candidate','all',t,t,relative)
        lag_high = relative>=a.stale_ms
        frames.append((t,ns,r))
        last,last_t = ns,t
    end = float(rows[-1]['t'])
    if last_t is not None and (end-last_t)*1000>=a.stale_ms:
        event('timestamp_stale','all',last_t,end,(end-last_t)*1000)
    if not frames:
        event('no_valid_frames','all',float(rows[0]['t']),end,'No nonzero coherent SDK timestamp')
    report = dict(polls=len(rows),duration_s=end-float(rows[0]['t']),observed_frames=len(frames),
        observed_hz=(len(frames)-1)/(frames[-1][0]-frames[0][0]) if len(frames)>1 else 0,
        zero_timestamp_polls=zero,mixed_snapshot_polls=mixed,sdk_error_polls=errors,
        source_dt_ms=stats([v for t,v in source if v>0]),arrival_dt_ms=stats([v for t,v in arrival]),
        relative_delay_growth_ms=stats([v for t,v in lag]),
        poll_dt_ms=stats([float(r['poll_ms']) for r in rows[1:]]),
        thresholds=dict(stale_ms=a.stale_ms,gap_ms=a.gap_ms,step_m=a.step_m,rotation_deg=a.rotation_deg),
        limitations=['SDK cache polling is not packet capture; exact packet loss cannot be inferred.',
          'Timestamp bracket rejects visible mixed reads, but getters are not atomic.',
          'Pose coordinates assumed metres in Pico tracking space, not a robot/world map.',
          'Jump candidates may be fast motion, tracking loss or recenter; not proven corruption.',
          'Unchanged pose alone is not a dropout. No per-controller validity flag available.',
          'Intervals are between observed frames, not guaranteed consecutive source frames.',
          'Relative delay = local elapsed - source elapsed, referenced to running minimum per timestamp epoch.',
          'Delay growth/catch-up are backlog candidates only; clock drift and scheduler stalls can mimic them.',
          'SDK exposes latest cache, not queue depth or per-packet receive time; absolute one-way latency is unavailable.'])
    plot(a.out/'timing.svg','SDK arrival / source intervals',[
        ('arrival',arrival,'#168aad'),('source',source,'#e76f51')],yunit='Interval (ms)',thresholds=(a.gap_ms,))
    plot(a.out/'backlog.svg','Relative delay growth / backlog candidate (not absolute latency)',[
        ('relative delay',lag,'#805ad5')],yunit='Relative growth (ms)',thresholds=(a.stale_ms,))
    plot(a.out/'freshness.svg','Time since last observed SDK timestamp update (all coherent polls)',[
        ('unchanged timestamp age',freshness,'#e76f51')],yunit='Age (ms)',thresholds=(a.stale_ms,))
    plot(a.out/'arrival_vs_source.svg','Arrival vs source interval: y >> x may indicate catch-up',[
        ('observed frames',[(recv,src) for (_,recv),(_,src) in zip(arrival,source) if src>0],'#168aad')],
        xunit='Local observation interval (ms)',yunit='Source interval (ms)')
    plot(a.out/'polling.svg','Recorder scheduling and SDK read cost',[
        ('poll',[(float(r['t']),float(r['poll_ms'])) for r in rows[1:]],'#168aad'),
        ('SDK read',[(float(r['t']),float(r['read_ms'])) for r in rows],'#e76f51')],yunit='Duration (ms)')
    for h in HANDS:
        poses,steps,angles,speeds = [],[],[],[]
        previous = None
        invalid = 0
        for t,ns,r in frames:
            p = [float(r[h+'_'+x]) for x in AXES]
            if not all(math.isfinite(x) for x in p) or sum(x*x for x in p[3:])<.25:
                invalid += 1
                poses.append((t,None))
                previous = None
                event('invalid_pose',h,t,t,'')
                continue
            poses.append((t,p))
            if previous is not None:
                pt,pns,pp = previous
                step = math.dist(p[:3],pp[:3])
                dot = abs(sum(x*y for x,y in zip(p[3:],pp[3:])))
                norm = math.sqrt(sum(x*x for x in p[3:])*sum(x*x for x in pp[3:]))
                angle = math.degrees(2*math.acos(min(1.,dot/norm)))
                steps.append((t,step))
                angles.append((t,angle))
                if ns>pns:
                    speeds.append(step/((ns-pns)/1e9))
                if step>a.step_m or angle>a.rotation_deg:
                    event('pose_jump_candidate',h,pt,t,f'step_m={step:.6f};rotation_deg={angle:.3f}')
            previous = t,ns,p
        report[h] = dict(invalid_frames=invalid,step_m=stats([v for t,v in steps]),
                         rotation_deg=stats([v for t,v in angles]),speed_m_s=stats(speeds))
        for name,i,j in (('xy',0,1),('xz',0,2),('yz',1,2)):
            plot(a.out/f'{h}_map_{name}.svg',f'{h} tracking-space trajectory {name.upper()}',
                 [(h,[(p[i],p[j]) if p else (math.nan,math.nan) for t,p in poses],'#168aad')],
                 xunit=AXES[i]+' (m)',yunit=AXES[j]+' (m)',equal=True)
        plot(a.out/f'{h}_position.svg',h+' position',[
            (x,[(t,p[i] if p else math.nan) for t,p in poses],color)
            for i,(x,color) in enumerate(zip('xyz',('#e76f51','#2a9d8f','#457b9d')))],yunit='Position (m)')
        plot(a.out/f'{h}_step.svg',h+' observed frame displacement', [('step',steps,'#e76f51')],yunit='Step (m)',thresholds=(a.step_m,))
        plot(a.out/f'{h}_rotation.svg',h+' quaternion rotation step', [('angle',angles,'#457b9d')],yunit='Angle (deg)',thresholds=(a.rotation_deg,))
        plot(a.out/f'{h}_quaternion.svg',h+' raw orientation quaternion (q and -q are equivalent)',[
            (x,[(t,p[i+3] if p else math.nan) for t,p in poses],color)
            for i,(x,color) in enumerate(zip(AXES[3:],('#e76f51','#2a9d8f','#457b9d','#805ad5')))],yunit='Quaternion component')
    counts = {}
    for e in events:
        counts[e['kind']] = counts.get(e['kind'],0)+1
    report['event_counts'] = counts
    report['status'] = 'no_valid_frames' if not frames else 'review_candidates' if events else 'no_threshold_events'
    (a.out/'report.json').write_text(json.dumps(report,indent=2,allow_nan=False))
    with (a.out/'events.csv').open('w',newline='') as f:
        w = csv.DictWriter(f,fieldnames=['kind','hand','start_s','end_s','value'])
        w.writeheader()
        w.writerows(events)
    page = '<!doctype html><meta charset="utf-8"><title>Pico diagnostics</title><style>body{font:16px sans-serif;margin:30px;background:#eef2f6}img{width:100%;max-width:1100px}pre{white-space:pre-wrap}</style>'
    page += '<h1>Pico 双手柄位姿：断流、跳变与堆积候选</h1>'
    page += '<p>每个散点对应一个观察到的新 SDK 时间戳帧；原始 CSV 保留每次轮询。只读缓存采样，不是网络抓包。</p>'
    page += f'<h2>状态：{report["status"]} ｜有效帧 {len(frames)} ｜观察帧率 {report["observed_hz"]:.2f} Hz</h2>'
    page += '<p>帧间隔过大：更新中断候选。相对延迟持续增长：堆积候选。源时间快速追赶本机时间：恢复/追赶候选。均需结合采集调度图排除本机延迟。</p><pre>'
    page += html.escape(json.dumps(report,indent=2))+'</pre>'
    order = ['timing','freshness','backlog','arrival_vs_source','polling']
    order += [h+'_'+s for h in HANDS for s in ('position','quaternion','step','rotation','map_xy','map_xz','map_yz')]
    page += ''.join(f'<h2>{name}</h2><img src="{name}.svg">' for name in order)
    (a.out/'index.html').write_text(page)
    print(json.dumps(report,indent=2),flush=True)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('mode',choices=['record','analyze'])
    p.add_argument('--csv',type=Path)
    p.add_argument('--out',type=Path,default=Path('pico_'+time.strftime('%Y%m%d_%H%M%S')))
    p.add_argument('--duration',type=float,default=60)
    p.add_argument('--hz',type=float,default=250)
    p.add_argument('--stale-ms',type=float,default=100)
    p.add_argument('--gap-ms',type=float,default=50)
    p.add_argument('--step-m',type=float,default=.10)
    p.add_argument('--rotation-deg',type=float,default=30)
    a = p.parse_args()
    if not all(math.isfinite(x) and x>0 for x in (a.duration,a.hz,a.stale_ms,a.gap_ms,a.step_m,a.rotation_deg)):
        p.error('All numeric arguments must be finite and positive')
    if a.mode=='analyze' and a.csv is None:
        p.error('analyze requires --csv')
    a.out.mkdir(parents=True,exist_ok=True)
    if a.mode=='record' and (a.out/'samples.csv').exists():
        p.error('Output already contains samples.csv; choose a new directory')
    analyze(record(a) if a.mode=='record' else a.csv,a)


if __name__=='__main__':
    main()