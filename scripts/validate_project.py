"""Offline validation runner. Writes only validation reports and benchmark outputs."""
from __future__ import annotations
import argparse
import datetime as dt
import hashlib
import json
from pathlib import Path
import re
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[1]

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--benchmarks', action='store_true', help='Regenerate full 18-profile urban and standard 2D benchmarks')
    args = parser.parse_args()
    report = {'date': dt.datetime.now(dt.timezone(dt.timedelta(hours=8))).isoformat(), 'timezone': 'Asia/Shanghai', 'commands': [], 'checks': [], 'limitations': [
        'Wall-clock timing is local observed performance, with no universal real-time guarantee.',
        'Safety and recovery observations cover the recorded finite scenarios only.',
        'Distance caches are bounded, but retained task records, inputs and event history can grow during long sessions.',
        'CI workflow is configured. Hosted CI was not run by this local validation.',
        'The OSM fixture is a 2014 snapshot with three complete footprints, six excluded incomplete ways, assumed 9 m heights and five synthetic pads.'
    ]}
    def run(argv):
        start = time.perf_counter()
        result = subprocess.run(argv, cwd=ROOT, capture_output=True, text=True, encoding='utf-8', errors='replace')
        row = {'argv': [str(a) for a in argv], 'exit_code': result.returncode, 'seconds': round(time.perf_counter()-start, 3), 'stdout': result.stdout, 'stderr': result.stderr}
        match = re.search(r'Ran (\d+) tests?', result.stderr)
        if match:
            total = int(match.group(1))
            skip = re.search(r'skipped=(\d+)', result.stderr)
            failures = re.search(r'failures=(\d+)', result.stderr)
            errors = re.search(r'errors=(\d+)', result.stderr)
            skipped, failed, errored = (int(m.group(1)) if m else 0 for m in (skip, failures, errors))
            row.update(tests=total, skipped=skipped, failures=failed, errors=errored, passed=total-skipped-failed-errored)
        report['commands'].append(row)
        print(' '.join(str(a) for a in argv), 'exit', result.returncode, 'seconds', row['seconds'], flush=True)
        return row
    run([sys.executable, '-m', 'unittest', 'discover', '-s', 'tests', '-v'])
    optional = ROOT / '.venv' / ('Scripts/python.exe' if sys.platform == 'win32' else 'bin/python')
    if optional.exists():
        run([str(optional), '-m', 'unittest', 'discover', '-s', 'tests', '-v'])
    else:
        report['checks'].append({'name': 'optional scipy suite', 'status': 'skipped', 'reason': 'No existing .venv interpreter'})
    run([sys.executable, '-m', 'compileall', '-q', '-x', r'(^|[\\/])(\.venv|\.git|node_modules|browser-tools)([\\/]|$)', '.'])
    for path in ('drone_swarm_sim/static/city.js', 'scripts/browser_smoke.cjs'):
        run(['node', '--check', path])
    provenance = json.loads((ROOT/'scenarios/source_city_provenance.json').read_text(encoding='utf-8'))
    for name, path, expected in (
        ('Three.js SHA-256', ROOT/'drone_swarm_sim/static/three.module.js', 'ce1fa418de16a19495a9f72495580e3015d7745c296d3ce0485897f902ddedfb'),
        ('OSM raw SHA-256', ROOT/'scenarios'/provenance['raw_file'], provenance['raw_sha256'])):
        actual = hashlib.sha256(path.read_bytes()).hexdigest()
        report['checks'].append({'name': name, 'passed': actual == expected, 'expected': expected, 'actual': actual})
    if args.benchmarks:
        run([sys.executable, 'benchmark_urban.py', '--ticks', '120', '--seeds', '3'])
        run([sys.executable, 'benchmark.py'])
    urban_file = ROOT/'outputs/urban_benchmark.json'
    if urban_file.exists():
        urban = json.loads(urban_file.read_text(encoding='utf-8'))
        rows = urban['profiles']
        def bounds(values):
            values = list(values)
            return {'min': min(values), 'max': max(values)} if values else None
        report['urban_benchmark'] = {'profiles': len(rows), 'regenerated_this_run': args.benchmarks,
            'safety_violations': sum(r['safety_violations'] for r in rows),
            'admission_rate': bounds(r['metrics']['admission_rate'] for r in rows),
            'completion_rate_among_admitted': bounds(r['metrics']['completion_rate'] for r in rows),
            'tick_p95_ms': bounds(r['tick_ms']['p95'] for r in rows),
            'backlog_final': bounds(r['backlog_final'] for r in rows),
            'recovery_observed_profiles': sum(r['recovery_observed'] for r in rows),
            'replay_verified_profiles': sum(r['replay_verified'] for r in rows),
            'timing_scope': rows[0]['timing_scope'] if rows else None}
    browser_file = ROOT/'outputs/browser_smoke.json'
    if browser_file.exists():
        browser = json.loads(browser_file.read_text(encoding='utf-8'))
        report['browser_existing_artifact'] = {'finished': browser.get('finished'), 'passed': browser.get('passed'), 'checks': len(browser.get('checks', [])), 'passed_checks': sum(bool(c.get('passed')) for c in browser.get('checks', [])), 'executed_by_this_runner': False}
    source_files = [p for p in ROOT.rglob('*') if p.is_file() and p.suffix in ('.py', '.js', '.cjs') and not any(v in p.relative_to(ROOT).parts for v in ('.venv', '.git', 'node_modules', 'outputs', '__pycache__'))]
    report['source_sha256'] = {str(p.relative_to(ROOT)).replace('\\', '/'): hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(source_files)}
    report['passed'] = all(r['exit_code'] == 0 for r in report['commands']) and all(c.get('passed', True) for c in report['checks']) and report.get('urban_benchmark', {}).get('safety_violations', 0) == 0
    output = ROOT/'outputs'
    output.mkdir(exist_ok=True)
    (output/'validation_report.json').write_text(json.dumps(report, ensure_ascii=False, indent=2)+'\n', encoding='utf-8')
    lines = ['# Local validation report', '', 'Recorded '+report['date']+' (Asia/Shanghai).', '', '| Command | Exit | Seconds | Passed | Skipped |', '|---|---:|---:|---:|---:|']
    for row in report['commands']:
        lines.append('| `'+ ' '.join(row['argv'])+'` | '+str(row['exit_code'])+' | '+str(row['seconds'])+' | '+str(row.get('passed', '—'))+' | '+str(row.get('skipped', '—'))+' |')
    lines += ['', '## Asset checks', '']+[ '- '+c['name']+' '+str(c.get('passed', c.get('status'))) for c in report['checks']]
    for key in ('urban_benchmark', 'browser_existing_artifact'):
        if key in report:
            lines += ['', '## '+key.replace('_', ' '), '', '```json', json.dumps(report[key], ensure_ascii=False, indent=2), '```']
    lines += ['', '## Scope and limitations', '']+['- '+s for s in report['limitations']]
    lines += ['', 'Full command logs and source checksums are retained in `validation_report.json`.', '', 'Overall local validation '+('passed.' if report['passed'] else 'failed.')]
    (output/'validation_report.md').write_text('\n'.join(lines)+'\n', encoding='utf-8')
    return 0 if report['passed'] else 1

if __name__ == '__main__':
    raise SystemExit(main())
