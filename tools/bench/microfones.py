# microfones.py <engine> <out dir>: one roller pull heard from outside, at the intake and at the exhaust
import sys,re,wave,numpy as np
e,out=sys.argv[1:3]; t=open('%s/%s.txt'%(out,e),errors='ignore').read(); fs=float(re.search(r'stem rate (\d+)',t)[1]); dur=float(re.findall(r'([\d.]+) s idle',t)[-1])
x=np.fromfile('build/stems/%s.f32'%e,np.float32).reshape(-1,8); x=x[-int(dur*fs):].astype(np.float64)
SR=44100; N=len(x); M=int(N*SR/fs); 
from numpy.fft import rfft,irfft
F=rfft(x,axis=0); f=np.fft.rfftfreq(N,1/fs); lp=lambda X,c:X/(1+1j*f/c)
EX,RU,TA,IN,MA,MU,WH,BL=[F[:,i] for i in range(8)]
MIC={'fora':(1,.35,900,1,.3,.05),'admissao':(.1,2,7000,1.5,.2,2),'escape':(2,.08,900,.2,.2,.02)}
rng=np.random.default_rng(7); n=int(.4*SR); tt=np.arange(n)/SR; w=rng.uniform(-1,1,n); y=0; h=np.zeros(n)
for i in range(n):
    a=1-np.exp(-2*np.pi*(1500+4500*np.exp(-tt[i]/.08))/SR); y+=a*(w[i]-y); h[i]=y
h*=(1-np.exp(-tt/.012))*np.exp(-6.91*tt/.55); h/=np.sqrt((h**2).sum())
for p,g in ((1.6,.45),(3.1,.35),(4.4,-.3),(5.9,.27),(7.7,.22),(10.3,-.18)): h[int(p/343*SR)]+=g
for name,(ex,in_,cut,en,room,ru) in MIC.items():
    Y=ex*(EX+TA+MU)+in_*lp(IN,cut)+en*(MA+WH+BL)+ru*RU; Y[f<18]=0
    s=irfft(Y[:M//2+1],M)*M/N; L=1<<int(np.ceil(np.log2(M+n))); g=int(.25/343*SR); s=s+.85*np.concatenate([np.zeros(g),s[:-g]]); s=s+room*irfft(rfft(s,L)*rfft(h,L),L)[:M]
    
    # limiter with look-ahead: 9 dB more level, peaks held at full scale
    s=s/abs(s).max()*2.8; W=int(.003*SR); from_=np.lib.stride_tricks.sliding_window_view(np.pad(abs(s),(W,W)),2*W+1).max(1)
    gain=1/np.maximum(from_,1.0); r=np.exp(-1/(.06*SR)); y=1.0
    for i in range(M): y=min(gain[i],1-(1-y)*r); gain[i]=y
    k=np.hanning(W); gain=np.convolve(np.pad(gain,(W//2,W-1-W//2),'edge'),k/k.sum(),'valid')[:M]; s=np.clip(s*gain,-1,1)*.97
    b=(s*8388607).astype('<i4').view(np.uint8).reshape(-1,4)[:,:3].tobytes()
    with wave.open('%s/%s_%s.wav'%(out,e,name),'wb') as wv: wv.setnchannels(1); wv.setsampwidth(3); wv.setframerate(SR); wv.writeframes(b)
