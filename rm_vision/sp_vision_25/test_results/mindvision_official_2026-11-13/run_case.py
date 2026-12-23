from pathlib import Path
import sys,json,hashlib
root=Path(__file__).resolve().parent
label,binary,config=sys.argv[1:]
if not label.replace('_','').isalnum():raise ValueError('invalid case label')
config=Path(config).resolve();saved=root/(label+'.yaml');saved.write_bytes(config.read_bytes())
s=Path('test_results/mindvision_tongji_2026-11-13/run_instrumented.py').read_text()
s=s.replace("out=root/'official_instrumented'","out=root/"+repr(label))
s=s.replace("'build/mindvision-tongji/official_instrumented'",repr(binary))
s=s.replace("str(root/'camera.yaml')",repr(str(saved)))
exec(compile(s,__file__,'exec'))
