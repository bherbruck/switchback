from pathlib import Path as P
import json
arrays=[json.load(open('scoot%d.json'%i)) for i in range(3)]
away=json.load(open('pushaway.json'))
away=[r for r in away if r[0]<2090]+[[2090,*next(row[1:] for row in away if row[0]>=2090)]]
json.dump(arrays+[away],open('shift.json','w'))
