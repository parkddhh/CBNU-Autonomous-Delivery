import numpy as np
from detect import detect
for name in ('scene','npc','cone','combined'):
    a=np.load('validation/perception/'+name+'.npy')
    b=detect(a[:,:3])
    kinds=[v['kind'] for v in b]
    assert ('cone?' in kinds)==(name in ('cone','combined')), (name,kinds)
    assert ('vehicle?' in kinds)==(name in ('npc','combined')), (name,kinds)
    print(name,kinds)
for slope in (-.10,0.,.10):
    x,y=np.meshgrid(np.arange(-9,28,.12),np.arange(-9,9,.12))
    p=np.column_stack((x.ravel(),y.ravel(),(-1.88+slope*x).ravel()))
    assert not detect(p)
    t,h=np.meshgrid(np.arange(0,6.28,.3),np.arange(.05,.68,.06))
    r=.18*(1-h/.7)
    cone=np.column_stack(((8+r*np.cos(t)).ravel(),(1+r*np.sin(t)).ravel(),(-1.88+slope*8+h).ravel()))
    assert any(v['kind']=='cone?' for v in detect(np.vstack((p,cone))))
    print('grade',slope,'OK')
