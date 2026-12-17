"""Bundle closed logs and the matching finalized MCAP, excluding credentials and previous runs."""
from datetime import datetime
import hashlib, json, os, re, sys, tarfile
from pathlib import Path

root=Path.cwd()
run=Path(sys.argv[1]).resolve()
if run.parent!=root.parent or not re.fullmatch(r'run-[0-9]{8}T[0-9]{6}Z-[A-Za-z0-9]{6}',run.name):
    raise SystemExit('Unexpected run location')
archive=run.with_suffix('.tar')
tmp=run.with_suffix('.tar.part')
stamp=datetime.fromisoformat((run/'start').read_text().strip().replace('Z','+00:00')).timestamp()
def addtree(t,path,prefix):
    if path.is_symlink(): raise ValueError('Refusing symlink '+str(path))
    for f in path.rglob('*'):
        if f.is_file() and not f.is_symlink() and f.name!='.env':
            t.add(f,arcname=run.name+'/'+prefix+'/'+str(f.relative_to(path)),recursive=False)
with tarfile.open(tmp,'w') as t:
    addtree(t,run,'diagnostics')
    logs=root/'logs'
    for folder in (logs/run.name,logs/'drive-test',logs/'manual',logs/'viewer'):
        if not folder.is_dir() or folder.is_symlink():continue
        for manifest in folder.glob('*/*/manifest.json'):
            if manifest.is_symlink() or manifest.parent.is_symlink():continue
            started=datetime.fromisoformat(json.loads(manifest.read_text())['wall_time_utc']).timestamp()
            if started>=stamp: addtree(t,manifest.parent,str(manifest.parent.relative_to(root)))
    if (run/'session').is_file():
        session=(run/'session').read_text().strip()
        if not re.fullmatch(r'ranger-[0-9]{8}T[0-9]{6}Z-[a-f0-9]{8}',session):raise ValueError(session)
        bag=root/'bags'/session
        if not (bag/'.recording-complete').is_file() or not (bag/'metadata.yaml').is_file() or not any(bag.glob('*.mcap')):
            raise ValueError('Incomplete recording')
        addtree(t,bag,'bags/'+session)
if archive.exists(): raise FileExistsError(archive)
os.replace(tmp,archive)
digest=hashlib.sha256()
with archive.open('rb') as f:
    for block in iter(lambda:f.read(1024*1024),b''):digest.update(block)
archive.with_suffix('.tar.sha256').write_text(digest.hexdigest()+'  '+archive.name+'\n')
print('Saved',archive, 'and SHA-256 checksum')
