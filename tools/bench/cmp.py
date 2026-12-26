import csv,sys,glob,os
a,b=sys.argv[1:3]
for f in sorted(glob.glob(f'build/bench/{b}/*.csv')):
    n=os.path.basename(f)[:-4]
    A={round(float(r['rpm'])/100):r for r in csv.DictReader(open(f'build/bench/{a}/{n}.csv'))}
    print(n)
    for r in csv.DictReader(open(f)):
        o=A.get(round(float(r['rpm'])/100),{})
        print(f"  {r['rpm']:>6} Nm {o.get('torque_nm','-'):>7} -> {r['torque_nm']:>7}  bar {o.get('peak_pressure_bar','-'):>6} -> {r['peak_pressure_bar']:>6}")
