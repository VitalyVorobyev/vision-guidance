import math,re
D="WORK/rev310-plates"
R=[]
for l in open(D+"/out_head.txt"):
    a=l.split()
    if len(a)<13: continue
    st=[tuple(map(float,x.split(','))) for x in re.findall(r"\(([-\d.,]+)\)",a[11])]
    R.append((a[0],int(a[1]),a[2],None if a[3]=='-' else (float(a[3]),float(a[4])),float(a[5][6:]),st,l.strip()))
print("both sides, plate height -> points; height error/plate; side error")
for lo,hi in ((.6,1),(1,2),(2,3),(3,5),(5,10.1)):
    for sg in (1,-1):
        for dn in "0","25":
            S=[r for r in R if r[0]=="both_equal" and r[2]==dn and lo<=sg*r[5][0][3]<hi]
            P=[r for r in S if r[3]]
            q=[abs(r[3][1]) for r in P]; s=[abs(r[3][0]) for r in P]
            print(f"{sg*lo:5} to {sg*hi:5} dn {dn:>2}: {len(S):3} profiles, {len(P):3} points, height err >1: {sum(x>1 for x in q)}, max {max(q,default=0):.2f}; side >0.6: {sum(x>.6 for x in s)}, >1: {sum(x>1 for x in s)}, max {max(s,default=0):.2f}")
print("side worst with |p|<=3.5")
for r in sorted((r for r in R if r[0]=="both_equal" and r[3] and abs(r[5][0][3])<=3.5),key=lambda r:-abs(r[3][0]))[:8]: print(r[6])
for fam in ("strip","skew_v","none","one","round","tilted","at_end","slanted"):
  for dn in "0","25":
    P=[r for r in R if r[0]==fam and r[2]==dn]; Q=sorted((r for r in P if r[3] and math.hypot(*r[3])>1),key=lambda r:-math.hypot(*r[3]))
    print(fam,dn,len(P),"none",sum(r[3] is None for r in P),">1:",len(Q)); [print("   ",r[6]) for r in Q[:5]]
print("=====")
B=[r for r in R if r[0]=="both_equal" and r[2]=="0" and r[5][0][3]>1]
for lo,hi in ((0,3),(3,6),(6,9),(9,12),(12,15)):
    S=[r for r in B if lo<=min(r[5][0][1],r[5][1][1])<hi]; P=[r for r in S if r[3]]
    print("smaller gap",lo,hi,"profiles",len(S),"points",len(P),"height>1",sum(abs(r[3][1])>1 for r in P),"side>1",sum(abs(r[3][0])>1 for r in P))
for lo,hi in ((0,2),(2,5),(5,8),(8,15)):
    P=[r for r in B if r[3] and lo<=abs(r[5][0][1]-r[5][1][1])<hi]; print("gap difference",lo,hi,"points",len(P),"side>1",sum(abs(r[3][0])>1 for r in P))
D2=[r for r in R if r[0]=="both_diff" and r[2]=="0" and r[3] and math.hypot(*r[3])>1]
print("both_diff wrong",len(D2),"largest plate difference",max(abs(r[5][0][3]-r[5][1][3]) for r in D2))
Q=[r for r in R if r[0]=="both_equal" and r[2]=="0" and r[3] and 1.4<r[5][0][3]<3.2]
for r in Q[:12]: print(r[6])
