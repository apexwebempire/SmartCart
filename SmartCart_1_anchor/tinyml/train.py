import numpy as np, pandas as pd, json, time
from sklearn.neural_network import MLPRegressor
from sklearn.preprocessing import StandardScaler
from sklearn.metrics import mean_absolute_error, confusion_matrix, accuracy_score
d=pd.read_csv('data.csv')
X_cols=['d','az','up','los','clos','usF','usL','usR']
runs=d.run.unique(); rng=np.random.default_rng(0); rng.shuffle(runs)
test_runs=set(runs[:60])  # 20% of runs held out entirely
tr=d[~d.run.isin(test_runs)]; te=d[d.run.isin(test_runs)]
sc=StandardScaler().fit(tr[X_cols])
Xtr,Xte=sc.transform(tr[X_cols]),sc.transform(te[X_cols]); ytr,yte=tr[['L','R']].values,te[['L','R']].values
m=MLPRegressor(hidden_layer_sizes=(16,16),activation='relu',max_iter=400,early_stopping=True,random_state=0)
m.fit(Xtr,ytr); p=np.clip(m.predict(Xte),0,100)
def cls(y):
    L,R=y[:,0],y[:,1]; out=np.where(L+R<2,0, np.where(L-R>5,3, np.where(R-L>5,1,2))); return out  # 0 stop,1 left,2 straight,3 right
names=['stop','left','straight','right']
yt,yp=cls(yte),cls(p)
res={}
res['train_samples']=len(tr); res['test_samples']=len(te); res['train_runs']=len(runs)-60; res['test_runs']=60
res['MAE_L']=float(mean_absolute_error(yte[:,0],p[:,0])); res['MAE_R']=float(mean_absolute_error(yte[:,1],p[:,1]))
res['action_accuracy']=float(accuracy_score(yt,yp))
for mode in ['ANGLE','SEEK','HOLD','STOPPED']:
    k=(te['mode']==mode).values
    res[f'MAE_{mode}']=float(np.mean(np.abs(yte[k]-p[k]))); res[f'acc_{mode}']=float(accuracy_score(yt[k],yp[k]))
# safety: when rule says stop, how often does model command > 5% on either wheel
k=yt==0; res['stop_missed_pct']=float(100*np.mean((p[k]>5).any(axis=1)))
k=(te['usF']<40).values; res['front_obstacle_samples']=int(k.sum()); res['front_obstacle_moved_pct']=float(100*np.mean((p[k]>5).any(axis=1)))
cm=confusion_matrix(yt,yp,labels=[0,1,2,3])
nparams=sum(w.size for w in m.coefs_)+sum(b.size for b in m.intercepts_)
res['params']=int(nparams); res['int8_weights_bytes']=int(nparams)  # 1 byte each
res['float32_weights_bytes']=int(nparams*4)
macs=8*16+16*16+16*2; res['MACs_per_inference']=macs
print(json.dumps(res,indent=1)); print('confusion (rows=rule, cols=model):',names); print(cm)
json.dump({'results':res,'confusion':cm.tolist(),'labels':names},open('results.json','w'),indent=1)
