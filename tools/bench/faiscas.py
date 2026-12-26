import re,collections,sys
for e in sys.argv[1:]:
    L=[l for l in open('build/bench/sp_%s.txt'%e,errors='ignore').read().split('\n') if 'SPARK' in l]; L=L[len(L)//4:len(L)//2]
    c=collections.defaultdict(list)
    for l in L:
        m=re.match(r'SPARK (\d+) lit \d lam ([\d.]+) res ([\d.]+) .*sl ([\d.]+) last ([\d.]+)',l)
        if m: c[int(m[1])].append([float(x) for x in m.groups()[1:]])
    print(e,len(L)); 
    for k,v in sorted(c.items()):
        lam=sorted(x[0] for x in v); print('  cyl %2d sparks %d no flame %d poor %d lambda %.2f..%.2f..%.2f res %.2f'%(k,len(v),sum(x[2]<=0 for x in v),sum(x[3]<.8 for x in v),lam[len(v)//10],lam[len(v)//2],lam[-len(v)//10],sum(x[1] for x in v)/len(v)))
