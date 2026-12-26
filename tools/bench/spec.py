import wave,glob,numpy as np
for f in sorted(glob.glob(__import__('sys').argv[1]+'/*.wav')):
    w=wave.open(f); x=np.frombuffer(w.readframes(w.getnframes()),np.int16).astype(float)
    S=np.abs(np.fft.rfft(x*np.hanning(len(x))))**2; q=np.fft.rfftfreq(len(x),1/44100); T=S.sum()
    b=[0,100,500,2000,5000,10000,22050]
    r=[np.sqrt((c**2).mean()) for c in np.array_split(x,6)]
    print(f,f'{len(x)/44100:.1f}s peak {abs(x).max():.0f} clip {(abs(x)>=32767).mean()*100:.2f}% rms',[int(v) for v in r],'dB por banda',[round(10*np.log10(S[(q>=a)&(q<c)].sum()/T+1e-12),1) for a,c in zip(b,b[1:])])
