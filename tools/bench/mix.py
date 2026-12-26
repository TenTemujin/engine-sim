import sys,numpy as np
fs=60000
G={'2jz':(.55,.060,.20,.5),'ls':(.6,.063,.23,.4),'lfa':(.5,.063,.22,.4),'ej25':(.5,.057,.2,.5)}
def lp(X,f,fc): return X/(1+1j*f/fc)
def run(e,k8,tail,valve,steep):
    L,D,Dm,a=G[e]; x=np.fromfile('build/stems/%s.f32'%e,np.float32).reshape(-1,8); x=x[len(x)//2:int(len(x)*.8)].astype(float)
    N=len(x); f=np.fft.rfftfreq(N,1/fs); F=np.fft.rfft(x,axis=0)
    fl=10**(-min(22,6*a*L/D)/20); fc=450/(k8*(Dm-D)/2)
    ab=lambda X:fl*X+(1-fl)*lp(X,f,fc)
    T=lp(lp(F[:,2],f,steep),f,steep)
    Y=ab(F[:,0]+valve*lp(F[:,1],f,5000))+tail*T+F[:,3]+F[:,4]+F[:,5]+F[:,6]+F[:,7]
    y=np.fft.irfft(Y,N)
    P=abs(Y)**2; b=np.array([10*np.log10(P[(f>=c/2**.5)&(f<c*2**.5)].sum()) for c in [50,100,200,400,800,1600,3150,6300,12500]])
    return b-b.max(), 20*np.log10(abs(y).max()/y.std())
for p in [(8,1,1,1e9),(16,.4,.5,3000),(16,.25,.5,3000),(24,.3,.7,3000)]:
    print('packing 1/%d tail %.2f valve %.1f'%p[:3])
    for e in G: b,c=run(e,*p); print('  %-5s'%e+' '.join('%5.0f'%v for v in b)+'  crest %.1f'%c)
