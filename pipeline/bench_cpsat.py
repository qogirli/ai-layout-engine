"""Machine speed benchmark for the placement workload (no board data in it): the same kind of CP-SAT model as module_place.py
(rectangles that may turn 90 degrees, no_overlap_2d, half-perimeter wire length of nets), fixed random seeds.

  A. ONE worker, a fixed amount of solver work (deterministic time limit): the wall time is the speed of one core.
  B. K independent one-worker solves at the same time (K = logical CPUs): the wall time is the throughput of the whole machine
     (how many such solves per minute it finishes).
  C. ONE solve with 4 workers and then one with all CPUs, same wall limit: the objective reached (lower is better) is what a single
     big zone gets out of the machine in that time (a solver portfolio does not scale linearly with the number of workers).

usage: python bench_cpsat.py [label] [out.json]"""
import sys, os, time, json, random, platform, subprocess
import multiprocessing as mp

N_PARTS, N_NETS = 38, 120
REGION = (300, 250)                     # 0.1 mm units, about 60 % filled by the parts
SIZES = [(30, 14), (20, 20), (56, 28), (80, 46), (34, 22), (12, 12), (60, 25), (28, 28)]
DETERMINISTIC_LIMIT = 12.0              # A and B: the same solver work on every machine
WALL_LIMIT_C = 30.0


def build(seed):
    from ortools.sat.python import cp_model
    rnd = random.Random(seed)
    W, H = REGION
    m = cp_model.CpModel()
    parts, xs, ys = [], [], []
    for i in range(N_PARTS):
        w, h = rnd.choice(SIZES)
        turn = m.new_bool_var(f'turn{i}')
        ww = m.new_int_var(min(w, h), max(w, h), f'w{i}'); hh = m.new_int_var(min(w, h), max(w, h), f'h{i}')
        m.add(ww == w).only_enforce_if(turn.Not()); m.add(hh == h).only_enforce_if(turn.Not())
        m.add(ww == h).only_enforce_if(turn); m.add(hh == w).only_enforce_if(turn)
        x = m.new_int_var(0, W, f'x{i}'); y = m.new_int_var(0, H, f'y{i}')
        xe = m.new_int_var(0, W, f'xe{i}'); ye = m.new_int_var(0, H, f'ye{i}')
        m.add(xe == x + ww); m.add(ye == y + hh)
        xs.append(m.new_interval_var(x, ww, xe, f'ix{i}')); ys.append(m.new_interval_var(y, hh, ye, f'iy{i}'))
        parts.append((x, y, ww, hh))
    m.add_no_overlap_2d(xs, ys)
    terms = []
    for _ in range(N_NETS):
        members = rnd.sample(range(N_PARTS), rnd.choice([2, 2, 3, 4]))
        lx = m.new_int_var(0, 2 * W, ''); hx = m.new_int_var(0, 2 * W, ''); ly = m.new_int_var(0, 2 * H, ''); hy = m.new_int_var(0, 2 * H, '')
        for i in members:
            x, y, ww, hh = parts[i]
            m.add(lx <= 2 * x + ww); m.add(hx >= 2 * x + ww); m.add(ly <= 2 * y + hh); m.add(hy >= 2 * y + hh)
        terms.append(hx - lx + hy - ly)
    m.minimize(sum(terms))
    return m


def solve_one_worker(seed):
    from ortools.sat.python import cp_model
    m = build(seed)
    s = cp_model.CpSolver()
    s.parameters.num_workers = 1; s.parameters.random_seed = seed; s.parameters.max_deterministic_time = DETERMINISTIC_LIMIT
    t0 = time.time(); status = s.solve(m)
    return time.time() - t0, s.objective_value if status in (cp_model.OPTIMAL, cp_model.FEASIBLE) else None


def solve_workers(seed, workers, seconds):
    from ortools.sat.python import cp_model
    m = build(seed)
    s = cp_model.CpSolver()
    s.parameters.num_workers = workers; s.parameters.random_seed = seed; s.parameters.max_time_in_seconds = seconds
    status = s.solve(m)
    return s.objective_value if status in (cp_model.OPTIMAL, cp_model.FEASIBLE) else None, s.status_name(status)


def cpu_name():
    try:
        if platform.system() == 'Windows':
            return subprocess.run(['powershell', '-NoProfile', '-Command', '(Get-CimInstance Win32_Processor).Name'], capture_output=True, text=True).stdout.strip()
        for line in open('/proc/cpuinfo'):
            if line.startswith('model name'): return line.split(':', 1)[1].strip()
    except Exception:
        pass
    return platform.processor()


if __name__ == '__main__':
    label = sys.argv[1] if len(sys.argv) > 1 else platform.node()
    out = sys.argv[2] if len(sys.argv) > 2 else None
    import ortools
    cpus = os.cpu_count() or 1
    result = dict(label=label, cpu=cpu_name(), logical_cpus=cpus, ortools=ortools.__version__, python=platform.python_version())
    print(result, flush=True)
    # A: one core
    t, obj = solve_one_worker(1)
    result['A_one_worker_wall_s'] = round(t, 1); result['A_objective'] = obj
    print(f"A  one worker, {DETERMINISTIC_LIMIT:g} deterministic seconds of work: {t:.1f} s wall, objective {obj}", flush=True)
    # B: every CPU busy with its own one-worker solve
    t0 = time.time()
    with mp.Pool(cpus) as pool: runs = pool.map(solve_one_worker, range(10, 10 + cpus))
    total = time.time() - t0
    result['B_parallel_total_wall_s'] = round(total, 1); result['B_solves'] = cpus
    result['B_each_wall_s'] = [round(r[0], 1) for r in runs]
    result['B_solves_per_minute'] = round(cpus / total * 60, 1)
    print(f"B  {cpus} one-worker solves at once: {total:.1f} s wall in total (each {min(r[0] for r in runs):.1f}..{max(r[0] for r in runs):.1f} s) = {cpus / total * 60:.1f} solves per minute", flush=True)
    # C: one solve, 4 workers and all CPUs
    for workers in sorted({4, cpus}):
        objs = []
        for seed in (21, 22):
            obj, status = solve_workers(seed, workers, WALL_LIMIT_C); objs.append(obj)
        result[f'C_{workers}_workers_objectives'] = objs
        print(f"C  {workers} workers, {WALL_LIMIT_C:g} s wall, two models: objectives {objs}", flush=True)
    if out:
        os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True)
        json.dump(result, open(out, 'w'), indent=1)
    print('done', flush=True)
