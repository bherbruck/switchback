import json
from pathlib import Path as P
def read(f):return json.loads(P(f).read_text())
P('takeoff.json').write_text(json.dumps(read('focused.json')+[read('chosen.json')[2]]))
