"""Copy a stopped Pi checkout including dirty/untracked runtime files.
Never runs motors or changes the source. Destination must be new and outside source.
Logs, virtualenvs and bytecode are excluded; code, assets, config and .git are copied.
A before/after hash check detects concurrent changes. --verify rechecks a snapshot.
"""
import argparse,hashlib,json,shutil,subprocess
from pathlib import Path
EXCLUDED={'logs','.venv','venv','__pycache__','.pytest_cache'}

def hashes(root):
    result={}
    for p in sorted(root.rglob('*')):
        rel=p.relative_to(root)
        if any(x in EXCLUDED for x in rel.parts) or rel.as_posix()=='SNAPSHOT.json':continue
        if p.is_symlink():raise ValueError('External/runtime symlink needs manual preservation: '+str(p))
        if p.is_file():result[rel.as_posix()]=hashlib.sha256(p.read_bytes()).hexdigest()
    return result

def preserve(source,dest):
    source=source.resolve();dest=dest.resolve()
    if not source.is_dir() or not (source/'.git').is_dir():raise ValueError('source must be a Git checkout')
    if dest.exists() or source==dest or source in dest.parents:raise ValueError('destination must be new and outside source')
    status=subprocess.check_output(['git','-C',str(source),'status','--porcelain=v1','--untracked-files=all'],text=True)
    head=subprocess.check_output(['git','-C',str(source),'rev-parse','HEAD'],text=True).strip()
    before=hashes(source)
    shutil.copytree(source,dest,ignore=shutil.ignore_patterns(*EXCLUDED),symlinks=True)
    if hashes(source)!=before or hashes(dest)!=before:raise RuntimeError('Files changed or copy mismatch; snapshot is NOT verified')
    (dest/'SNAPSHOT.json').write_text(json.dumps(dict(source=str(source),head=head,status=status,
        excluded=sorted(EXCLUDED),files=before,physical_completion_verified=False),indent=2))
    return len(before)

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('source',type=Path);p.add_argument('destination',type=Path,nargs='?');p.add_argument('--verify',action='store_true');a=p.parse_args()
    if a.verify:
        saved=json.loads((a.source/'SNAPSHOT.json').read_text())
        if hashes(a.source)!=saved['files']:raise SystemExit('Snapshot mismatch')
        print('Snapshot hashes verified; physical success is not inferred')
    else:
        if a.destination is None:p.error('destination required')
        print('Verified copied files:',preserve(a.source,a.destination))
