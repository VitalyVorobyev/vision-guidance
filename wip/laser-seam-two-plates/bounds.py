"""Lost runs per class over all development scenes. bounds.py DEV RR (dev/{DEV}_{ur,abb}.json, rr/RR.jsonl or 'old')"""
import json,sys,math
S='WORK/seam/'; dev,rr=sys.argv[1:3]
def cp(k,n,a=.05):  # Clopper-Pearson upper end, two-sided 95 %
    if k>=n: return 1.0
    f=lambda p:sum(math.comb(n,i)*p**i*(1-p)**(n-i) for i in range(k+1)); lo,hi=k/n,1.0
    for _ in range(60):
        m=(lo+hi)/2
        if f(m)>a/2: lo=m
        else: hi=m
    return hi
def fam(k):
    k=k.lower(); mv='moving' in k or 'motion' in k
    if mv: return 'moving, overhead or search' if k.startswith(('overhead','search')) else 'moving, wrist'
    if k.startswith('overhead'): return 'overhead, spatter' if 'spatter' in k else 'overhead, losses' if 'losses' in k else 'overhead, noise' if 'nois' in k else 'overhead, clean'
    if k.startswith('search'): return 'search'
    if 'spatter' in k: return 'wrist, spatter'
    if k=='preset': return 'preset'
    return 'wrist, no spatter'
T={}
def add(k,m,n,stop,who):
    a=T.setdefault(fam(k),{}); a.setdefault('n',0); a['n']+=1
    a['main']=a.get('main',0)+m; a['new']=a.get('new',0)+n
    if m and not n: a['stop' if stop else 'err']=a.get('stop' if stop else 'err',0)+1; a.setdefault('l',[]).append(who)
for c in('ur','abb'):
    A,B=[{(r['kind'],r['key']):r['summary'] for r in json.load(open(f'{S}dev/{n}_{c}.json'))} for n in('main',dev)]
    for k in A: add(k[0],A[k]['success'],B[k]['success'],any('stopped' in f for f in B[k]['failure_reasons']),f'{k[1]}{c}')
for l in open(S+'../rev42-scenes/results.jsonl' if rr=='old' else f'{S}rr/{rr}.jsonl'):
    r=json.loads(l); h=r['head' if rr=='old' else 'new']; add(r['cls'],r['main']['ok'],h['ok'],h['cause'] is not None,f"{r['seed']}{r['cell']}")
print('| class | runs | pass main | pass new | lost by stop | lost by error | upper 95 % stop | error | all |')
for k,a in sorted(T.items()):
    s,e,n=a.get('stop',0),a.get('err',0),a['n']; print(f"| {k} | {n} | {a['main']} | {a['new']} | {s} | {e} | {100*cp(s,n):.1f} % | {100*cp(e,n):.1f} % | {100*cp(s+e,n):.1f} % | {a.get('l','')}")
