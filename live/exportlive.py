from train import *
x=np.load(sys.argv[1]+'.npy')
Path('../app/steer.json').write_text(json.dumps((x*scale+zero).tolist()))
print((x*scale+zero).round(5))
