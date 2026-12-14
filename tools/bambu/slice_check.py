"""Нарезка столов в Bambu Studio (CLI) для проверки: граммы, время, поддержки, картинка каждого стола.
python slice_check.py  ->  print/bambu/check/*.gcode.3mf, *.png, slice.json
Профили: Bambu Lab P1S 0.4 + 0.20mm Standard + Bambu PLA Basic (у A1/X1C/P1P результат почти такой же).
"""
import os, json, glob, subprocess, zipfile, re

APP = subprocess.run(['flatpak', 'info', '--user', '--show-location', 'com.bambulab.BambuStudio'],
                     capture_output=True, text=True).stdout.strip()
PROF = os.path.join(APP, 'files/share/BambuStudio/profiles/BBL')
ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '../../print/bambu'))
OUT = os.path.join(ROOT, 'check')
SETTINGS = {'ostalnye': dict(wall_loops='3', sparse_infill_density='20%'), 'zheltye': dict(wall_loops='2', sparse_infill_density='10%')}

_index = {}
for kind in ('machine', 'process', 'filament'):
    for f in glob.glob(os.path.join(PROF, kind, '*.json')):
        try:
            j = json.load(open(f))
        except Exception:
            continue
        if 'name' in j:
            _index[(kind, j['name'])] = j


def resolve(kind, name):
    j = dict(_index[(kind, name)])
    if j.get('inherits'):
        base = resolve(kind, j['inherits'])
        base.update(j)
        j = base
    j.pop('inherits', None)
    return j


def write(kind, name, over, path):
    j = resolve(kind, name)
    j.update(over)
    j['from'] = 'system' if not over else 'User'
    j['name'] = name if not over else name + ' (robodog)'
    if over:
        j['inherits'] = ''
    json.dump(j, open(path, 'w'), indent=1)
    return path


def main():
    os.makedirs(OUT, exist_ok=True)
    mach = write('machine', 'Bambu Lab P1S 0.4 nozzle', {}, os.path.join(OUT, 'machine.json'))
    fil = write('filament', 'Bambu PLA Basic @BBL X1C', {}, os.path.join(OUT, 'filament.json'))
    res = {}
    for f in sorted(glob.glob(os.path.join(ROOT, 'plate_*.3mf'))):
        name = os.path.basename(f)[:-4]
        g = 'zheltye' if 'zheltye' in name else 'ostalnye'
        over = dict(SETTINGS[g], sparse_infill_pattern='gyroid', enable_support='1', support_type='tree(auto)')
        proc = write('process', '0.20mm Standard @BBL X1C', over, os.path.join(OUT, f'process_{g}.json'))
        od = os.path.join(OUT, name); os.makedirs(od, exist_ok=True)
        cmd = ['flatpak', 'run', '--command=bambu-studio', '--filesystem=' + os.path.dirname(ROOT), 'com.bambulab.BambuStudio',
               '--load-settings', f'{mach};{proc}', '--load-filaments', fil, '--slice', '0', '--arrange', '0', '--orient', '0', '--debug', '1',
               '--export-3mf', f'{name}.gcode.3mf', '--outputdir', od, f]
        r = subprocess.run(cmd, capture_output=True, text=True, timeout=1800)
        out = {'rc': r.returncode}
        z = os.path.join(od, f'{name}.gcode.3mf')
        if os.path.exists(z):
            with zipfile.ZipFile(z) as zf:
                for n in zf.namelist():
                    if n.endswith('slice_info.config'):
                        s = zf.read(n).decode()
                        out['время'] = re.findall(r'key="prediction" value="([^"]+)"', s)
                        out['г'] = re.findall(r'key="weight" value="([^"]+)"', s)
                        out['м'] = re.findall(r'used_m="([^"]+)"', s)
                        out['поддержки'] = re.findall(r'key="support_used" value="([^"]+)"', s)
                    if re.search(r'Metadata/plate_\d+\.png$', n):
                        open(os.path.join(OUT, f'{name}.png'), 'wb').write(zf.read(n))
        else:
            out['err'] = (r.stdout + r.stderr)[-1500:]
        res[name] = out
        print(name, json.dumps(out, ensure_ascii=False), flush=True)
    json.dump(res, open(os.path.join(OUT, 'slice.json'), 'w'), ensure_ascii=False, indent=1)


if __name__ == '__main__':
    main()
