import sys, numpy as np
R=8.314462
for f in sys.argv[2:]:
    d=np.loadtxt(f,delimiter=','); cyl=int(sys.argv[1])
    a,V,P,T,n,xf,xo,xi,lit,pi,ti,pe,te,b=d.T
    i=np.where((lit[1:]>0)&(lit[:-1]==0))[0]     # ignitions
    if len(i)<3: print(f,'ignitions',len(i)); continue
    s=slice(i[-3],i[-1]); N=2
    Vs=V[s].max()-V[s].min(); w=P[s][:-1]*np.diff(V[s])
    k=i[-1]; dV=np.gradient(V)
    # gas exchange: the two strokes that start and end around the low pressure TDC
    Pm=(P[s][:-1]); q=np.arange(len(w)); 
    tdc=[j for j in range(s.start+1,s.stop-1) if V[j]<=V[j-1] and V[j]<V[j+1]]
    bdc=[j for j in range(s.start+1,s.stop-1) if V[j]>=V[j-1] and V[j]>V[j+1]]
    pump=0
    for t in tdc:
        if P[t]<5e5:
            l=max([x for x in bdc if x<t],default=s.start); r=min([x for x in bdc if x>t],default=s.stop-1)
            pump+=np.sum(P[l:r]*np.diff(V[l:r+1]))
    npump=sum(P[t]<5e5 for t in tdc)
    fuel=n[k]*xf[k]*0.100; burnt=b[i[-1]]-b[i[-2]]; Q=(b[i[-1]]-b[i[-3]])*44e6
    air=n[k]*xo[k]/0.2095; res=xi[k]-xo[k]*(1/.2095-1)
    print(f"{f.split('/')[-1]:14s} VE {air*R*298/(101325*Vs):.2f} res {res:.2f} Tign {T[k]:.0f} Pign {P[k]/1e5:.1f} Tmax {T[s].max():.0f} Pmax {P[s].max()/1e5:.0f} CR {V[s].max()/V[s].min():.1f}"
     f" imep {w.sum()/N/Vs/1e5:.2f} pmep {pump/max(npump,1)/Vs/1e5:.2f} bar  eff {w.sum()/Q if Q else 0:.2f} Wi_torque {cyl*w.sum()/N/(4*np.pi):.0f} Nm  Pin {pi[s].mean()/1e3:.0f} Tin {ti[s].mean():.0f} Pex {pe[s].mean()/1e3:.0f} Tex {te[s].mean():.0f}")
    for t in range(0,720,45): pass
