"""Verify packaged source hashes before any hardware is opened."""
import hashlib,json
from pathlib import Path
root=Path(__file__).resolve().parents[1]
data=json.loads((root/'V2_BUNDLE.json').read_text())
bad=[name for name,sha in data['files'].items() if not (root/name).is_file() or hashlib.sha256((root/name).read_bytes()).hexdigest()!=sha]
if bad:raise SystemExit('Bundle mismatch: '+', '.join(bad))
print('V2 bundle verified:',len(data['files']),'files; hardware not opened')
