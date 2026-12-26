# hastes.py engine...: level and octave shape of every sound source of a pull
import sys,numpy as np
N=['pulse','valve','tail','intake','manifold','muffler','whir','block']
for e in sys.argv[1:]:
    fs=float(open('build/stems/%s.txt'%e).read().split('stem rate')[1].split()[0]); x=np.fromfile('build/stems/%s.f32'%e,np.float32).reshape(-1,8)
    x=x[len(x)//2:int(len(x)*.8)].astype(float); L=8192; w=np.hanning(L); f=np.fft.rfftfreq(L,1/fs); ref=None
    for k in range(8):
        P=np.mean([np.abs(np.fft.rfft(w*x[i:i+L,k]))**2 for i in range(0,len(x)-L,L)],0)
        b=np.array([10*np.log10(P[(f>=c/2**.5)&(f<c*2**.5)].sum()+1e-20) for c in [50,100,200,400,800,1600,3150,6300,12500]])
        if ref is None: ref=b.max()
        print('%-5s %-9s'%(e,N[k])+' '.join('%5.0f'%v for v in b-ref))
