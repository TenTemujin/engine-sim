import sys,wave,numpy as np
B=[20,60,120,250,500,1000,2000,5000,12000]
for f in sys.argv[1:]:
    w=wave.open(f); r=w.getframerate(); x=np.frombuffer(w.readframes(w.getnframes()),np.int16).astype(float)
    if w.getnchannels()>1: x=x[::w.getnchannels()]
    print(f, f"{len(x)/r:.1f}s peak {abs(x).max():.0f} clip {(abs(x)>=32767).mean()*100:.2f}%"); print('   fase    rms ',*[f'{a:>6}' for a in B[:-1]])
    for n,a,b in [('carga',.2,1.1),('subida1',2,5),('subida2',6,9.8),('corte',10,12),('alivio',12.2,13.4)]:
        y=x[int(a*r):int(b*r)]; S=abs(np.fft.rfft(y*np.hanning(len(y))))**2; q=np.fft.rfftfreq(len(y),1/r)
        print(f'{n:>8} {np.sqrt((y**2).mean()):6.0f}',*[f'{10*np.log10(S[(q>=c)&(q<d)].sum()/S.sum()+1e-9):6.1f}' for c,d in zip(B,B[1:])])
