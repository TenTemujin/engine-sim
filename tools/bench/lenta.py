# lenta.py files... : idle character. Envelope periodicity (firing), cycle to cycle change, spectrum
import sys,subprocess,numpy as np
exec(open(__file__.replace('lenta.py','real.py')).read().split("print('%-22s'%'file'")[0])
for f in sys.argv[1:]:
    f,*r=f.split('@'); x=load(f)
    if r: a,b=map(float,r[0].split('-')); x=x[int(a*44100):int(b*44100)]
    b,c,n,cr=desc(x)
    e=np.abs(x); k=220; e=e[:len(e)//k*k].reshape(-1,k).mean(1); e-=e.mean(); fs=44100/k
    A=np.correlate(e,e,'full')[len(e)-1:]; A/=A[0]; lo,hi=int(fs/45),int(fs/2)
    p=lo+np.argmax(A[lo:hi]); env=np.std(e)/np.mean(np.abs(x))
    print('%-16s'%f.split('/')[-1][:16]+' '.join('%4.0f'%v for v in b)+' cent %5.0f noise %5.1f crest %4.1f | env period %.1f Hz corr %.2f depth %.2f'%(c,n,cr,fs/p,A[p],env))
