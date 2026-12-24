import csv,sys,numpy as np
for d in sys.argv[1:]:
    try: R=list(csv.DictReader(open(d+'/result.csv')))
    except FileNotFoundError: print(d.split('/')[-1],'아직 없음'); continue
    ok=np.array([r['flat']=='True' and float(r['lost_mL'])<=.1 for r in R]); n=np.array([float(r['strokes']) for r in R]); w=np.array([float(r['worst_before']) for r in R]); L=np.array([float(r['lost_mL']) for r in R]); m=np.where(ok,n,15)
    b=[(2,5),(5,8),(8,10),(10,12.01)]
    print(d.split('/')[-1],f"합격 {ok.sum()}/{len(R)} 중앙값(그대로) {np.median(n):g} 중앙값(불합격 15) {np.median(m):g} 평균 {m.mean():.2f} 흘림 {(L>.1).sum()} | "+' '.join(f'{a}~{int(c)}: {ok[(w>=a)&(w<c)].sum()}/{((w>=a)&(w<c)).sum()}' for a,c in b),f'범위 밖 {((w<2)|(w>=12.01)).sum()}', f'worst {w.min():.2f}~{w.max():.2f}')
