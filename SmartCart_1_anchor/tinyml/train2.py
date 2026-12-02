import numpy as np, pandas as pd, json
from sklearn.neural_network import MLPRegressor
from sklearn.preprocessing import StandardScaler
from sklearn.metrics import mean_absolute_error, accuracy_score
d=pd.read_csv('data.csv'); d['turn']=d.L-d.R
X_cols=['d','az','up','los','clos','usF','usL','usR']
runs=d.run.unique(); rng=np.random.default_rng(0); rng.shuffle(runs); test_runs=set(runs[:60])
mv=d[d['mode'].isin(['ANGLE','SEEK'])]
tr=mv[~mv.run.isin(test_runs)]; te=mv[mv.run.isin(test_runs)]
sc=StandardScaler().fit(tr[X_cols]); m=MLPRegressor(hidden_layer_sizes=(16,16),max_iter=400,early_stopping=True,random_state=0).fit(sc.transform(tr[X_cols]),tr.turn)
p=m.predict(sc.transform(te[X_cols]))
def c(t): return np.where(t>5,2,np.where(t<-5,0,1))
out={}
for mode in ['ANGLE','SEEK']:
    k=(te['mode']==mode).values
    out[mode]={'samples':int(k.sum()),'turn_MAE_pct':float(mean_absolute_error(te.turn[k],p[k])),
               'turn_direction_acc':float(accuracy_score(c(te.turn.values[k]),c(p[k]))),
               'baseline_always_straight_acc':float(np.mean(c(te.turn.values[k])==1))}
print(json.dumps(out,indent=1)); json.dump(out,open('results_steering.json','w'),indent=1)
