import wave,glob,numpy as np
for f in sorted(glob.glob('es/sound-library/**/*.wav',recursive=True)):
    try: w=wave.open(f)
    except Exception as e: print(f,e); continue
    x=np.frombuffer(w.readframes(w.getnframes()),np.int16).astype(float)/32768
    x=x[::w.getnchannels()][:10000]; H=abs(np.fft.rfft(x,65536)); q=np.fft.rfftfreq(65536,1/w.getframerate())
    b=[20,60,100,200,500,1000,2000,5000,10000]
    print(f[17:],w.getframerate(),w.getnchannels(),len(x),'L2 %.2f'%np.sqrt((x**2).sum()),[int(10*np.log10((H[(q>=a)&(q<c)]**2).mean()+1e-12)) for a,c in zip(b,b[1:])])
