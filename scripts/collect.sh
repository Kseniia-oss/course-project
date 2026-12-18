#!/usr/bin/env bash
set -e
cd "$(dirname "$0")/.."
python3 - <<'PY'
from pathlib import Path
from zipfile import ZipFile, ZIP_DEFLATED
with ZipFile('R12_results.zip','w',ZIP_DEFLATED) as out:
    for path in [Path('doctor.txt'),Path('tests.txt'),*Path('runs').rglob('*')]:
        if not path.is_file() or 'sim' in path.parts:
            continue
        if path.name=='simulator.log':
            out.writestr(str(path),path.read_bytes()[-60000:])
        elif path.suffix in {'.txt','.json','.jsonl','.csv','.npz','.png','.log'}:
            out.write(path)
print('R12_results.zip')
PY
