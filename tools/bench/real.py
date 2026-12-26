# real.py files... : third-octave shape and tonality of recordings, for comparison with simulated pulls
import sys,subprocess,numpy as np
def load(f):
    r=subprocess.run(['ffmpeg','-v','error','-i',f,'-ac','1','-ar','44100','-f','f32le','-'],capture_output=True).stdout
    return np.frombuffer(r,np.float32).astype(float)
def desc(x,fs=44100,N=8192):
    w=np.hanning(N); H=N//2
    S=np.array([np.abs(np.fft.rfft(w*x[i:i+N]))**2 for i in range(0,len(x)-N,H)])
    e=S.sum(1); S=S[e>np.percentile(e,60)]        # the loud part: under load
    P=S.mean(0); f=np.fft.rfftfreq(N,1/fs)
    c=[50,100,200,400,800,1600,3150,6300,12500]
    b=[10*np.log10(P[(f>=k/2**.5)&(f<k*2**.5)].sum()+1e-20) for k in c]; b=np.array(b)-max(b)
    # share of energy in noise (floor between harmonics) 300-3000 Hz
    k=(f>300)&(f<3000); Q=S[:,k]; fl=np.median(Q[:,:Q.shape[1]//21*21].reshape(len(Q),-1,21),2)*21/.69
    nz=10*np.log10(np.minimum(fl.sum(1)/Q.sum(1),1).mean())
    cent=(P*f).sum()/P.sum(); cr=20*np.log10(np.abs(x).max()/np.sqrt((x**2).mean()))
    return b,cent,nz,cr
print('%-22s'%'file'+' '.join('%5s'%k for k in ['50','100','200','400','800','1k6','3k15','6k3','12k5'])+'  centroid noise crest')
for f in sys.argv[1:]:
    b,c,n,cr=desc(load(f)); print('%-22s'%f.split('/')[-1][:22]+' '.join('%5.0f'%v for v in b)+'  %6.0f %5.1f %5.1f'%(c,n,cr))
