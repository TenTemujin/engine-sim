import sys, numpy as np
for f in sys.argv[1:]:
    d=np.loadtxt(f,delimiter=','); a,V,P,T,n,xf,xo,xi,lit,*_,b=d.T
    i=np.where((lit[1:]>0)&(lit[:-1]==0))[0][-2]; j=i+1
    while lit[j]: j+=1
    f0=n[i]*xf[i]*.100; x=(b[i:j]-b[i])/f0; tdc=i+np.argmin(V[i:j]); w=4000/60*360
    deg=lambda k:(k-tdc)*da
    da=360/ (np.median(np.diff(np.where((V[1:-1]<V[:-2])&(V[1:-1]<=V[2:]))[0])))
    g=lambda q:deg(i+np.argmax(x>=q*x[-1]))
    print(f.split('/')[-1],f"spark {deg(i):.0f} 10% {g(.1):.0f} 50% {g(.5):.0f} 90% {g(.9):.0f} end {deg(j):.0f}  burnt/total {x[-1]:.2f}  fuel left {n[j]*xf[j]*.100/f0:.2f}  o2 left {n[j]*xo[j]/(n[i]*xo[i]):.2f}")
