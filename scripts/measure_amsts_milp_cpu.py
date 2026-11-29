"""Measure the frozen v4 solver for one customer-size/fleet pair."""
import ctypes
from ctypes import wintypes
from hashlib import sha256
import json
from math import ceil, isclose
import os
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
from zipfile import ZipFile

BUNDLE = Path('experiments/tables678_irace_v4/full_20261123/bundle').resolve()
VARIANT = 'switch_dr_sa'


def process_clock():
    get_times = ctypes.WinDLL('kernel32', use_last_error=True).GetProcessTimes
    get_times.argtypes = [wintypes.HANDLE] + [ctypes.POINTER(wintypes.FILETIME)] * 4
    get_times.restype = wintypes.BOOL

    def cpu_seconds(process):
        created, exited, kernel, user = (wintypes.FILETIME() for _ in range(4))
        if not get_times(process._handle, *(ctypes.byref(t) for t in (created, exited, kernel, user))):
            raise ctypes.WinError(ctypes.get_last_error())
        return sum((t.dwHighDateTime << 32) | t.dwLowDateTime for t in (kernel, user)) / 1e7

    return cpu_seconds


def run_group(customers, fleet, work):
    manifest = json.loads((BUNDLE / 'manifest.json').read_text())
    exe = BUNDLE / manifest['binary']
    digest = sha256(exe.read_bytes()).hexdigest()
    assert digest == manifest['binary_sha256'] and manifest['algorithm_policy'] == 'irace-v4'
    params = manifest['parameters'] | manifest['vehicle_parameters']
    inputs = {}
    with ZipFile(BUNDLE / 'inputs.zip') as archive:
        for entry in manifest['instances']:
            if entry['customers'] != customers:
                continue
            name = entry['instance']
            for member in entry['files']:
                data = archive.read(member['path'])
                assert sha256(data).hexdigest() == member['sha256']
                (work / Path(member['path']).name).write_bytes(data)
            inputs[name] = tuple(work / f'{name}{ext}.txt' for ext in ('', '.vmax_ij', '.theta_ijl'))
    tasks = [r for r in manifest['tasks'] if r['variant'] == VARIANT and r['n'] == customers]
    assert len(inputs) == 12 and len(tasks) == 120
    assert {(t['instance'],t['seed']) for t in tasks} == {(i,s) for i in inputs for s in range(42,52)}
    segment = ceil(params['cseg'] * customers)
    cpu_seconds = process_clock()
    runner_cpu = subprocess.check_output(
        ['pwsh', '-NoProfile', '-Command', '(Get-CimInstance Win32_Processor).Name'], text=True,
    ).strip()
    env = dict(os.environ, PAPER_VARIANT=VARIANT, OMP_NUM_THREADS='1',
               OPENBLAS_NUM_THREADS='1', MKL_NUM_THREADS='1')
    result = work / 'result.json'
    measurements = []
    for task in tasks:
        instance, seed, iterations = task['instance'], task['seed'], task['iterations']
        path, vmax, theta = inputs[instance]
        command = [str(exe), str(path), '--attempts=1', f'--trucks={fleet}', f'--drones={fleet}',
                   f'--seed={seed}', f'--iters={iterations}', f'--segment-iters={segment}',
                   f'--truck-vmax-file={vmax}', f'--truck-theta-file={theta}', f'--result-json={result}']
        command.extend(f'--{key.replace("_", "-")}={val}' for key, val in params.items())
        with subprocess.Popen(command, cwd=work, env=env, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE) as proc:
            try:
                _, stderr = proc.communicate(timeout=60)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.communicate()
                raise
            if proc.returncode:
                raise RuntimeError(f'{instance}, seed {seed}: {stderr.decode(errors="replace")}')
            cpu = cpu_seconds(proc)
        sol = json.loads(result.read_text())
        result.unlink()
        assert sol['feasible'] and sol['stop_reason'] == 'iteration_budget'
        assert (sol['n'],sol['seed'],sol['iteration_budget'],sol['completed_iterations'],
                sol['segment_iters']) == (customers,seed,iterations,iterations,segment)
        assert all(sol['enabled_components'][x] for x in (
            'adaptive_selection','mode_switching','simulated_annealing','destroy_repair'))
        assert all(isclose(sol['parameters'][name],v,rel_tol=0,abs_tol=1e-10) for name,v in params.items())
        trucks, drones = sol['truck_routes'], sol['drone_routes']
        assert len(trucks) == len(drones) == fleet
        assert sorted(n for route in trucks+drones for n in route if n) == list(range(1,customers+1))
        measurements.append(dict(instance=instance, seed=seed, fleet=fleet, cpu=cpu, solution=sol))
    return dict(protocol=manifest['protocol_id'], solver_sha256=digest, runner_cpu=runner_cpu,
                runner_image=os.environ.get('ImageVersion'), github_run=os.environ['GITHUB_RUN_ID'],
                commit=os.environ['GITHUB_SHA'], measurements=measurements)


if __name__ == '__main__':
    n, fleet = map(int, sys.argv[1:])
    with TemporaryDirectory() as tmp:
        data = run_group(n, fleet, Path(tmp))
    Path('cpu-results.json').write_text(json.dumps(data, allow_nan=False), encoding='utf-8')
