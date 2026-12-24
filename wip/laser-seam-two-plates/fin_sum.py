"""Judges the last test by the conditions of the page. fin_sum.py [DIR]"""
import json,sys
S='WORK/seam/'; D=sys.argv[1] if len(sys.argv)>1 else S+'fin'
names=sys.argv[2:4] if len(sys.argv)>3 else ('before','after')
src=open(S+'bounds.py').read(); G={}; exec('import math\n'+src[src.index('def cp'):src.index('T={}')],G); fam=G['fam']
LIM={'wrist, no spatter':(3,3,3),'wrist, spatter':(1,1,1),'moving, wrist':(1,4,4),'search':(2,2,2),'overhead, clean':(2,1,2),'overhead, spatter':(2,1,2),'overhead, noise':(2,2,2),'preset':(0,0,0)}
T={}; lost=[]; wrong=0
for c in('ur','abb'):
    A,B=[{(r['kind'],r['key']):r['summary'] for r in json.load(open(f'{D}/{n}_{c}.json'))} for n in names]
    assert set(A)==set(B),'other scenes'
    for k in A:
        a=T.setdefault(fam(k[0]),dict(n=0,b=0,a=0,s=0,e=0)); a['n']+=1; a['b']+=A[k]['success']; a['a']+=B[k]['success']
        if A[k]['success'] and not B[k]['success']:
            st=any('stopped' in f for f in B[k]['failure_reasons']); a['s' if st else 'e']+=1; lost.append((*k,c,'stop' if st else 'other',B[k]['failure_reasons'][-1][:150]))
print('| Class | Runs | Pass, before / after | Lost by a stop (limit) | by another limit | both | Result |')
for k,a in sorted(T.items()):
    l=LIM[k]; ok=a['s']<=l[0] and a['e']<=l[1] and a['s']+a['e']<=l[2] and (k.startswith('moving') or a['a']>=a['b']); wrong+=not ok
    print(f"| {k} | {a['n']} | {a['b']} / {a['a']} | {a['s']} ({l[0]}) | {a['e']} ({l[1]}) | {a['s']+a['e']} ({l[2]}) | {'ok' if ok else 'MISSED'} |")
print('all',sum(a['n'] for a in T.values()),'pass',sum(a['b'] for a in T.values()),'->',sum(a['a'] for a in T.values()),'| classes missed:',wrong)
for x in lost: print('  lost',*x)
