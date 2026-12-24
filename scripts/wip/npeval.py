import glob,math,sys,json,collections
SIG=float(sys.argv[1]) if len(sys.argv)>1 else .35; C=float(sys.argv[2]) if len(sys.argv)>2 else 4.; PI=.7
dens=.25/1.5; none=1-dens*4
def g(k):
    if k==16: return math.log10((1-PI)*none/none) if 0 else math.log10(1-PI)
    a,b=k*.25,(k+1)*.25
    hn=(math.erf(b/SIG/2**.5)-math.erf(a/SIG/2**.5))/.25
    return math.log10((PI*hn+(1-PI)*dens)/dens)
G=[g(k)/C for k in range(17)]
if __name__=='__main__':
    print('g*%g'%C,[round(x*C,2) for x in G])
    R=collections.Counter(); show=[]
    for f in sorted(glob.glob(sys.argv[3] if len(sys.argv)>3 else 'npx/*.txt')):
        part=f.split('_')[1]; sc=collections.defaultdict(list)
        ser='edge' if json.load(open(f[:-4]+'.json'))['config'].get('in_view') else 'ordinary'
        for l in open(f):
            t=l.split()
            if t[0]!='NP': continue
            h=[int(x) for x in t[15].split(',')]
            sc[int(t[1])].append(dict(k=int(t[2]),mm=float(t[3]),deg=float(t[4]),amm=float(t[6]),adeg=float(t[7]),miss=int(t[8]),st=t[13],s=sum(x*y for x,y in zip(h,G))))
        for seed,ps in sc.items():
            key=(part,ser); R[key+('scenes',)]+=1
            a=ps[0]; cls=lambda p:'right' if p['mm']<1.5 and p['deg']<1 else 'small' if p['mm']<=3 and p['deg']<=5 else 'WRONG'
            near=[p for p in ps if p['amm']<=5 and p['adeg']<=10]
            b=max(near,key=lambda p:p['s'])
            if a['st']=='Tracked': R[key+('now '+cls(a),)]+=1
            if b['st']=='Tracked': R[key+('new '+cls(b),)]+=1
            if a['st']=='Tracked' or b['st']=='Tracked':
                R[key+(cls(a)+'>'+cls(b),)]+=cls(a)!=cls(b)
            # best rival that is another pose (1.5 mm / 1 deg away from b), any class
            riv=[p for p in near if cls(p)!=cls(b) or abs(p['mm']-b['mm'])>1.5]
            if b['st']=='Tracked' and riv:
                m=b['s']-max(p['s'] for p in riv); R[key+('margin<2 '+cls(b),)]+=m<2
                if m<2 or cls(b)=='WRONG' or cls(a)=='WRONG': show.append((seed,part,ser,cls(a),cls(b),round(a['mm'],2),round(b['mm'],2),round(m,1)))
            elif cls(a)=='WRONG' and a['st']=='Tracked' or (cls(b)=='WRONG' and b['st']=='Tracked'): show.append((seed,part,ser,cls(a),cls(b),round(a['mm'],2),round(b['mm'],2),'alone'))
    ks=sorted({k[:2] for k in R}); cols=sorted({k[2] for k in R})
    for k in ks: print(*k,{c:R[k+(c,)] for c in cols if R[k+(c,)]})
    print(len(show)); [print(*s) for s in show[:60]]
