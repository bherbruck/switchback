"""Train a mirrored, six-keyframe roll from both settled sides of the optional test rig.
Run in a scratch copy of live after build.cmd. Keep ../app alongside it.
"""
import json
from pathlib import Path
import numpy as np
app = Path('../app')
if __name__ == '__main__':
    bars = json.loads((app/'hoops.json').read_text())
    xml = json.loads((app/'worlds.json').read_text())[2]['xml']
    tubes = ''.join(f'<geom type="capsule" fromto="{" ".join(map(str,b))}" size=".004" density="1150"/>' for b in bars)
    model = xml.replace('<geom name="hull"', '<body name="RollHoops">'+tubes+'</body><geom name="hull"')
    # pool.cpp loads robot.xml at import. Restore the original file immediately.
    path = Path('robot.xml')
    original = path.read_bytes()
    try:
        path.write_text(model)
        from base import initial,idx,simulate,train
    finally:
        path.write_bytes(original)
    stance = initial[45:]
    def drop(sign):
        angle = sign*(np.pi-.2)
        q = initial[:45].copy()
        q[:7] = [0,.193*np.sin(angle),.184-.193*np.cos(angle),np.cos(angle/2),np.sin(angle/2),0,0]
        q[idx] = stance
        q[23:] = 0
        return simulate(q,np.tile(stance,(1,2200,1)))[0,-1,:45]
    starts = [drop(1), drop(-1)]
    def clip(x):
        return np.clip(x,[-.553,-.52,-2.055]*2,[.553,1.568,-.005]*2)
    def loss(x):
        costs = []
        for i,q in enumerate(starts):
            rows = clip(x)
            if i:
                rows = rows[:,:,[3,4,5,0,1,2]]
                rows[:,:,::3] *= -1
            target = np.repeat(np.tile(rows,(1,1,2)),165,axis=1)
            u = np.concatenate((target,np.tile(stance,(len(x),660,1))),axis=1)
            y = simulate(q,u,10)
            up = 1-2*(y[:,:,4]**2+y[:,:,5]**2)
            err = 4*(1-up[:,-1])+1-up.mean(axis=1)
            err += .000075*y[:,:,77].sum(axis=1)+.002*(y[:,1:,26].clip(-10,10)**2).mean(axis=1)
            err += .3*abs(y[:,-1,47]-.161)+.04*abs(y[:,-1,26])
            costs.append(err)
        return np.mean(costs,0)+.4*np.max(costs,0), np.array(costs).T
    # Warm start from the first successful single-sided simulation.
    seed = np.array([[-.553,-.45132,-.52801,.553,.61065,-.67341],
        [-.4497,.91205,-.005,.553,1.568,-.48008],
        [.553,1.49268,-1.2329,.553,1.568,-.09675],
        [.553,.75812,-1.19188,.26942,.87799,-1.65103],
        [.16858,.21483,-1.44936,.553,1.568,-.005],
        [-.19927,.51247,-1.04046,-.553,1.568,-1.3898]])
    rows = clip(train(loss,seed,70,.13,'roll',28,seed=274))
    print(loss(rows[None]))
    Path('roll.json').write_text(json.dumps(rows.tolist(),indent=2)+'\n')
