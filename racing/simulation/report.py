"""Standalone SVG/HTML plots and machine-readable experiment evidence."""
import csv
from collections import defaultdict
from html import escape
import json
from pathlib import Path
from racing.simulation.runner import MODES

COLORS = dict(zip(MODES, ('#db711b', '#1479bc', '#8c46bb')))


def write_json(path, value):
    path.write_text(json.dumps(value, indent=2, ensure_ascii=False, allow_nan=False) + '\n', encoding='utf-8')


def save_run(root, result):
    s = result['summary']
    folder = root / 'runs' / f"{s['scenario']}__{s['mode']}__seed{s['seed']}"
    folder.mkdir(parents=True, exist_ok=True)
    write_json(folder / 'summary.json', s)
    write_json(folder / 'events.json', result['events'])
    write_json(folder / 'config.json', {'environment': result['environment'],
                                      'controller': result['controller_config'],
                                      'track_points': result['track'].points,
                                      'track_width_m': result['track'].width,
                                      'track_closed': result['track'].closed, 'initial_pose': result['initial_pose']})
    with (folder / 'trajectory.csv').open('w', newline='', encoding='utf-8') as f:
        if result['rows']:
            writer = csv.DictWriter(f, fieldnames=list(result['rows'][0]))
            writer.writeheader()
            writer.writerows(result['rows'])
    return folder.relative_to(root).as_posix()


def svg_plot(results, path):
    track = results[0]['track']
    all_points = [p for wall in track.walls for p in wall]
    all_points += [(r['x_m'], r['y_m']) for result in results for r in result['rows']]
    all_points += [r['initial_pose'][:2] for r in results]
    xmin, xmax = min(p[0] for p in all_points), max(p[0] for p in all_points)
    ymin, ymax = min(p[1] for p in all_points), max(p[1] for p in all_points)
    scale = min(800 / max(.5, xmax - xmin), 420 / max(.5, ymax - ymin))
    def xy(p):
        return (450 + (p[0] - (xmin + xmax) / 2) * scale,
                305 - (p[1] - (ymin + ymax) / 2) * scale)
    def pts(points):
        return ' '.join(f'{x:.2f},{y:.2f}' for x, y in map(xy, points))
    parts = ['<svg xmlns="http://www.w3.org/2000/svg" width="900" height="600" viewBox="0 0 900 600">',
             '<rect width="900" height="600" fill="#f8fafc"/>',
             f'<text x="30" y="30" font-family="sans-serif" font-size="21" fill="#172b45">{escape(results[0]["summary"]["scenario"])} — SYNTHETIC / A2 unchanged</text>']
    for i, mode in enumerate(MODES):
        parts.append(f'<text x="{30 + i * 285}" y="58" font-family="sans-serif" font-size="15" fill="{COLORS[mode]}">{mode}</text>')
    center = track.points + (track.points[:1] if track.closed else [])
    parts.append(f'<polyline points="{pts(center)}" fill="none" stroke="#bcc9d6" stroke-dasharray="5 5"/>')
    for a, b in track.walls:
        parts.append(f'<polyline points="{pts([a,b])}" fill="none" stroke="#34465a" stroke-width="2"/>')
    for result in results:
        rows, s = result['rows'], result['summary']
        points = [(r['x_m'], r['y_m']) for r in rows] or [result['initial_pose'][:2]]
        if rows:
            points.append((rows[-1]['next_x_m'], rows[-1]['next_y_m']))
        color = COLORS[s['mode']]
        dash = ' stroke-dasharray="7 5"' if s['mode'] == 'pure_pursuit_fallback' else ''
        parts.append(f'<polyline points="{pts(points)}" fill="none" stroke="{color}" stroke-width="2" opacity=".7"{dash}/>')
        if points:
            x, y = xy(points[0])
            parts.append(f'<circle cx="{x}" cy="{y}" r="5" fill="{color}"/>')
            x, y = xy(points[-1])
            parts.append(f'<rect x="{x-4}" y="{y-4}" width="8" height="8" fill="{color}"/>')
            from racing.simulation.vehicle import Vehicle
            for row in rows[::max(1, len(rows)//8)]:
                car = Vehicle(row['x_m'], row['y_m'], row['yaw_rad'])
                parts.append(f'<polygon points="{pts(car.footprint(result["environment"]["vehicle"]))}" fill="none" stroke="{color}" stroke-width=".7" opacity=".35"/>')
        if s['collision_count'] and points:
            x, y = xy(points[-1])
            parts.append(f'<path d="M{x-7},{y-7}L{x+7},{y+7}M{x-7},{y+7}L{x+7},{y-7}" stroke="#c82838" stroke-width="3"/>')
    parts.append(f'<path d="M50,530H{50+scale:.2f}" stroke="#34465a" stroke-width="2"/><text x="50" y="524" font-family="sans-serif" font-size="12">1 m</text>')
    parts.append('<text x="30" y="550" font-family="sans-serif" font-size="14">Circle: start · Square: end · Red X: collision · Outlines: full vehicle footprint</text>')
    parts.append('<text x="30" y="575" font-family="sans-serif" font-size="13">All seeds overlaid. Equal aspect ratio; distances in metres. Failures are retained in the result table.</text></svg>')
    path.write_text('\n'.join(parts), encoding='utf-8')


def make_report(root, results, metadata):
    root = Path(root)
    (root / 'plots').mkdir(parents=True, exist_ok=True)
    groups = defaultdict(list)
    summaries = []
    rows = []
    for result in results:
        link = save_run(root, result)
        s = dict(result['summary'], evidence=link)
        summaries.append(s)
        groups[s['scenario']].append(result)
        reason = ', '.join(f'{k}:{v}' for k, v in s['stop_reason_ticks'].items()) or '—'
        rows.append(f'<tr><td>{escape(s["scenario"])}</td><td>{s["mode"]}</td><td>{s["seed"]}</td>'
                    f'<td>{s["outcome"]}</td><td>{s["collision_count"]}</td><td>{s["elapsed_s"]:.2f}</td>'
                    f'<td>{s["stop_count"]}/{s["restart_count"]}</td><td>{s["min_wall_clearance_m"]:.3f}</td>'
                    f'<td>{escape(reason)}</td><td><a href="{link}/trajectory.csv">CSV</a> '
                    f'<a href="{link}/events.json">events</a> <a href="{link}/config.json">config</a> '
                    f'<a href="{link}/summary.json">summary</a></td></tr>')
    write_json(root / 'summary.json', {'metadata': metadata, 'runs': summaries})
    plot_html = []
    for name, group in groups.items():
        svg_plot(group, root / 'plots' / (name + '.svg'))
        plot_html.append(f'<figure><a href="plots/{name}.svg"><img src="plots/{name}.svg" alt="{name} trajectory" loading="lazy"></a></figure>')
    aggregate = ['<h2>정책별 전체 결과</h2><table><tr><th>Mode</th><th>Completion</th><th>Collision runs</th><th>Stop / Restart</th></tr>']
    for mode in MODES:
        ss = [s for s in summaries if s['mode'] == mode]
        aggregate.append(f'<tr><td>{mode}</td><td>{sum(s["completed"] for s in ss)}/{len(ss)}</td>'
                         f'<td>{sum(s["collision_count"] for s in ss)}</td>'
                         f'<td>{sum(s["stop_count"] for s in ss)} / {sum(s["restart_count"] for s in ss)}</td></tr>')
    aggregate.append('</table>')
    html = '''<!doctype html><html lang="ko"><meta charset="utf-8"><title>A2 synthetic simulator results</title>
<style>body{font:15px system-ui,sans-serif;margin:30px;background:#f8fafc;color:#172b45}h1{font-size:26px}table{border-collapse:collapse;width:100%;background:white}td,th{padding:8px;border:1px solid #dce3eb;text-align:left}td:nth-child(9){max-width:300px;overflow-wrap:anywhere}th{background:#e6eef7;position:sticky;top:0}figure{margin:20px 0}img{max-width:100%;height:auto;border:1px solid #dce3eb}a{color:#1268a0}</style>
<h1>A2 경량 2D 시뮬레이션 — 가상 설정 전용</h1>
<p>실제 A2 제어기를 수정 없이 호출했습니다. 실차 검증 결과가 아닙니다. 충돌 시 종료하며 0회 충돌은 완주를 의미하지 않습니다.</p>
<p>Stop은 정지 명령 진입 횟수(최초 정지 포함), Restart는 이전 주행 후 재출발 횟수입니다. 실패 주행 시간은 완주 시간이 아닙니다. 모든 seed와 실패를 표시합니다.</p>
<p><a href="summary.json">전체 JSON / 실행 근거</a> · <a href="REPORT.md">비교 보고서</a></p>
AGGREGATE<details><summary>전체 run별 결과와 CSV / 설정 / 이벤트 보기</summary><table><thead><tr><th>Scenario</th><th>Mode</th><th>Seed</th><th>Outcome</th><th>Collisions</th><th>Elapsed s</th><th>Stop/Restart</th><th>Min clearance m</th><th>Stop reason:ticks</th><th>Evidence</th></tr></thead><tbody>'''
    (root / 'index.html').write_text(html.replace('AGGREGATE', ''.join(aggregate)) + '\n'.join(rows) + '</tbody></table></details><h2>주행 경로와 차량 외곽</h2>' + '\n'.join(plot_html) + '</html>', encoding='utf-8')
    md = ['# A2 가상 폐루프 비교 결과', '', '모든 수치는 가상 모델 결과다. A2 안전 조건은 변경하지 않았다.', '',
          '| 시나리오 | 방식 | 완주/시도 | 충돌 주행 | 평균 경과시간(s) | 정지/재출발 총합 | 최소 벽거리(m) | 주요 정지 원인 |',
          '|---|---|---:|---:|---:|---:|---:|---|']
    for name, group in groups.items():
        for mode in MODES:
            ss = [r['summary'] for r in group if r['summary']['mode'] == mode]
            if not ss:
                continue
            counts = defaultdict(int)
            for s in ss:
                for reason, n in s['stop_reason_ticks'].items():
                    counts[reason] += n
            top = max(counts, key=counts.get) if counts else '없음'
            md.append(f'| {name} | {mode} | {sum(s["completed"] for s in ss)}/{len(ss)} | '
                      f'{sum(s["collision_count"] for s in ss)} | {sum(s["elapsed_s"] for s in ss)/len(ss):.2f} | '
                      f'{sum(s["stop_count"] for s in ss)}/{sum(s["restart_count"] for s in ss)} | '
                      f'{min(s["min_wall_clearance_m"] for s in ss):.3f} | {top} |')
    md += ['', '시간은 종료까지의 경과시간이며 실패/timeout도 포함한다. 성공한 완주 시간은 summary.json의 completion_time_s를 사용한다.',
           '충돌은 첫 접촉에서 종료하므로 run당 0 또는 1이다. 최소 벽거리는 차량 외곽의 swept 검사 기반 보수적 하한이다.',
           '카메라는 벽 가림/FOV를 적용한 이상적인 metric 경로 센서이며 실제 영상 인식 정확도를 검증하지 않는다.',
           '초음파는 단일 ray 근사이다. 반사/다중경로/빔 폭/진동/미끄럼은 모델링하지 않는다.', '',
           '## 재현 근거', '', '```json', json.dumps(metadata, indent=2, ensure_ascii=False), '```', '',
           '상세 로그·설정·이벤트·그림은 [index.html](index.html), 전체 결과는 [summary.json](summary.json)에 있다.']
    (root / 'REPORT.md').write_text('\n'.join(md) + '\n', encoding='utf-8')
