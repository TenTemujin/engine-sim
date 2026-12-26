# parecido.py dir...: how alike the engines of a folder sound. 1/6 octave envelope of the
# loud revs, correlation between engines after removing the common slope
import sys,glob,subprocess,numpy as np
def load(f): return np.frombuffer(subprocess.run(['ffmpeg','-v','error','-i',f,'-ac','1','-ar','44100','-f','f32le','-'],capture_output=True).stdout,np.float32).astype(float)
def env(x,N=8192):
    P=np.mean([np.abs(np.fft.rfft(np.hanning(N)*x[i:i+N]))**2 for i in range(0,len(x)-N,N//2)],0); f=np.fft.rfftfreq(N,1/44100)
    c=60*2**(np.arange(0,46)/6); return np.log2(c),np.array([10*np.log10(P[(f>=k/1.06)&(f<k*1.06)].mean()+1e-20) if ((f>=k/1.06)&(f<k*1.06)).any() else np.nan for k in c])
for d in sys.argv[1:]:
    R=[]; names=[]
    for f in sorted(glob.glob(d+'/*.wav')+glob.glob(d+'/*.mp3')):
        c,e=env(load(f)); g=np.isfinite(e); e=np.interp(c,c[g],e[g]); R.append(e-np.polyval(np.polyfit(c,e,2),c)); names.append(f.replace('\\','/').split('/')[-1][:8])
    C=np.corrcoef(R); print(d,'mean corr %.2f'%C[np.triu_indices(len(C),1)].mean(),names); print(np.round(C,2))
