# rpm_real.py file ncyl: engine speed over time of a recording, from its strongest firing order
import sys,subprocess,numpy as np
f,n=sys.argv[1],int(sys.argv[2]); fs=11025
x=np.frombuffer(subprocess.run(['ffmpeg','-v','error','-i',f,'-ac','1','-ar',str(fs),'-f','f32le','-'],capture_output=True).stdout,np.float32).astype(float)
N=4096; rp=np.geomspace(600,9000,500); fr=np.fft.rfftfreq(4*N,1/fs); o=np.array([.5,1,1.5,2]); out=[]
for i in range(0,len(x)-N,fs//4):
    S=np.log1p(1e3*np.abs(np.fft.rfft(np.hanning(N)*x[i:i+N],4*N))/N); S-=np.convolve(S,np.ones(65)/65,'same')
    out.append(sum(w*np.interp(rp/60*n/2*k,fr,S) for k,w in ((1,1),(2,.6),(3,.4))))
C=np.array(out); D=C[0].copy(); B=[]
for c in C[1:]:                       # smoothest path
    J=np.array([D[max(0,j-14):j+15].max() for j in range(500)]); B.append([max(0,j-14)+int(D[max(0,j-14):j+15].argmax()) for j in range(500)]); D=J+c
j=int(D.argmax()); P=[j]
for b in B[::-1]: j=b[j]; P.append(j)
P=P[::-1]; lev=[20*np.log10(x[i:i+N].std()+1e-9) for i in range(0,len(x)-N,fs//4)]
print(f.split('/')[-1],'%.0f s'%(len(x)/fs)); print(' '.join('%.0f:%.0f/%.0f'%(k/4,rp[P[k]],lev[k]) for k in range(0,len(P),max(1,len(P)//70))))
