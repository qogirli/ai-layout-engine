"""Pick the first feasible input-zone enlargement (qogir 12-05 17:31: give the input zone more room; runs on lyl).

Variants, in order of preference (smallest change first): the input zone Z1 grows `extension` mm down along its left
column (polygon), the heater zone Z2 shifts down by the same amount, the MCU zone Z8 gives that strip under the heater
(keeping the 5 mm heater-MCU gap, rule P4); an escape halo of `halo` mm around the input fastons J7 / J6.
For each variant Z1, Z2 and Z8 are solved alone (module_place, ONLY_ZONES); the first one where all three are feasible
is written to out_floorplan.json.
usage: <venv python> pick_floorplan.py base_floorplan.json out_floorplan.json [seconds]
PICK_VARIANT=extension:halo (e.g. 8:3) tests only that variant (one GitHub Actions matrix job per variant);
PICK_SKIP_SOLVE=1 (with PICK_VARIANT) writes that variant floorplan without solving (it is already known to be feasible)."""
import sys, os, json, subprocess
here = os.path.dirname(os.path.abspath(__file__))
base_path, out_path = sys.argv[1], sys.argv[2]
SECONDS = sys.argv[3] if len(sys.argv) > 3 else '30'
base = json.load(open(base_path))
work = os.path.join(here, '_pick'); os.makedirs(work, exist_ok=True)
variants = [(e, h) for e in (5.0, 8.0, 10.0) for h in (4.0, 3.0, 2.0)]
if os.environ.get('PICK_VARIANT'): variants = [tuple(float(v) for v in os.environ['PICK_VARIANT'].split(':'))]
for extension, halo in variants:
    if True:
        f = json.loads(json.dumps(base)); z = f['zones_mm']
        z1 = z['Z1_ACInput_EMI']; z1 = z1 if isinstance(z1[0], list) else [z1]
        z2 = z['Z2_Heater']; z8 = z['Z8_MCU_Analog']; z8 = z8 if isinstance(z8[0], list) else [z8]
        x0, top, x1, bottom = z2
        z['Z1_ACInput_EMI'] = [z1[0], [x0, top, x1, top + extension]]
        z['Z2_Heater'] = [x0, top + extension, x1, bottom + extension]
        main8 = z8[0]
        z['Z8_MCU_Analog'] = [[x1, main8[1], main8[2], main8[3]], [main8[0], bottom + extension + 5.0, x1, main8[3]]]
        for r in ('RL1', 'R89'):
            if r in f.get('regions', {}): f['regions'][r] = [x0, top + extension, x1, f['regions'][r][3] + extension]
        f['escape_halo_mm'] = dict(f.get('escape_halo_mm') or {}, J7=halo, J6=halo)   # halos of the base floorplan stay (12-06: U1 in the MCU zone)
        f['_doc_input_enlargement'] = (f'pick_floorplan.py: input zone Z1 + {extension} mm down its left column, heater Z2 shifted '
                                       f'{extension} mm down, MCU Z8 gives the strip under the heater; escape halo {halo} mm around J7 / J6')
        trial = os.path.join(work, f'trial_{extension:g}_{halo:g}.json'); json.dump(f, open(trial, 'w'), indent=1)
        if os.environ.get('PICK_SKIP_SOLVE'): json.dump(f, open(out_path, 'w'), indent=1); print('written without solving', extension, halo); sys.exit(0)
        result = trial.replace('.json', '_place.json')
        env = dict(os.environ, SEQUENTIAL='1', ONLY_ZONES='Z1_ACInput_EMI,Z2_Heater,Z8_MCU_Analog', PYTHONUTF8='1')
        r = subprocess.run([sys.executable, os.path.join(here, 'module_place.py'), trial, result, SECONDS], cwd=here, env=env,
                           capture_output=True, text=True, encoding='utf-8', errors='replace')
        lines = [l.strip() for l in r.stdout.splitlines() if ' parts ' in l]
        failed = json.load(open(result)).get('failed_zones', ['?']) if os.path.exists(result) else ['no output']
        print(f'extension {extension} halo {halo}: failed {failed} | ' + ' | '.join(lines), flush=True)
        if not failed:
            json.dump(f, open(out_path, 'w'), indent=1); print('picked', extension, halo); sys.exit(0)
print('no variant feasible'); sys.exit(1)
