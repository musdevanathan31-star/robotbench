import sys
rows=[l.rstrip("\n").split("\t") for l in open(sys.argv[1],encoding="utf-8")]
last=""; out=[]
for n,c,tid,x,y,z in rows:
    c=c or last; last=c
    out.append((n,c,tid,int(x),int(y),int(z)))
i=0
while i<len(out):
    j=i
    while j+1<len(out) and out[j+1][1]==out[i][1]: j+=1
    seg=out[i:j+1]; xs=[s[3] for s in seg]; ys=[s[4] for s in seg]; zs=[s[5] for s in seg]
    print(f"{seg[0][0]:>4}-{seg[-1][0]:<4} {len(seg):3d} {out[i][1][:60]:60s} {seg[0][2]:22s} x{min(xs)}..{max(xs)} y{min(ys)}..{max(ys)} z{min(zs)}..{max(zs)}")
    i=j+1
