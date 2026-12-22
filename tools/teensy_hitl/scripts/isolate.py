"""Create or re-audit an independent snapshot. Never mutate the source."""
from pathlib import Path
import sys,hashlib,json,zipfile
root=Path(__file__).resolve().parents[1]
source=Path(sys.argv[1]).absolute()
copy=root/'runs'/'tony_inputs'
assert source.resolve()==source and not source.is_junction()
def digest(path):
    with path.open('rb') as f:
        return hashlib.file_digest(f,'sha256').hexdigest()

files=[source/n for n in ['run_TonyAircraft.m','TonyFlight.slx','Misc/SimLib.slx','Misc/MatlabLibraries.zip']]
for name in ['cases','Initialization','Params']:
    folder=source/name
    assert folder.resolve()==folder
    files.extend(sorted(f for f in folder.iterdir() if f.suffix in {'.m','.mat','.csv'}))
manifest={}
for f in files:
    assert f.resolve()==f and f.is_file() and not f.is_symlink()
    manifest[f.relative_to(source).as_posix()]=[digest(f),f.stat().st_size,f.stat().st_mtime_ns]
index=copy/'manifest.json'
if not index.exists():
    copy.mkdir(parents=True)
    for name in manifest:
        target=copy/name
        target.parent.mkdir(exist_ok=True)
        with (source/name).open('rb') as src,target.open('xb') as out:
            import shutil
            shutil.copyfileobj(src,out)
    with zipfile.ZipFile(copy/'Misc/MatlabLibraries.zip') as z:
        for item in z.infolist():
            target=copy/'lib'/item.filename
            assert target.resolve().is_relative_to(copy/'lib') and item.filename.endswith('.m')
            target.parent.mkdir(parents=True,exist_ok=True)
            with target.open('xb') as out:
                out.write(z.read(item))
    index.write_text(json.dumps(manifest,ensure_ascii=False,indent=2),encoding='utf8')
assert json.loads(index.read_text(encoding='utf8'))==manifest, 'source changed'
for name,entry in manifest.items():
    assert digest(copy/name)==entry[0] and not (copy/name).samefile(source/name)
with zipfile.ZipFile(copy/'Misc/MatlabLibraries.zip') as z:
    hashes={n:hashlib.sha256(z.read(n)).hexdigest() for n in z.namelist()}
    assert all(digest(copy/'lib'/n)==h for n,h in hashes.items())
(copy/'library.json').write_text(json.dumps(hashes,ensure_ascii=False,indent=2),encoding='utf8')
print('PASS',len(files),'original files,',len(hashes),'library members',copy)
