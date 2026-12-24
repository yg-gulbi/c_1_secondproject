import time,sys,torch
sys.argv=['x',sys.argv[1]]
src=open('cmp.py').read().split("net=ppo.Policy()")[0]; exec(src)
net=ppo.Policy().to(d)
def run(m,beds,a,n):
    torch.cuda.synchronize(); t=time.time(); y=beds.push(a).map; torch.cuda.synchronize(); print(f'B={B} {n} push {time.time()-t:.2f} s',flush=True); return y
with torch.no_grad():
    a=ppo.decode(net(z-z.mean((1,2),keepdim=True),torch.zeros(B,device=d))[0],z.mean((1,2))+2.9)
    o=old.Beds(z,WALLS,ps); n=new.Beds(z,WALLS,ps)
    y1=run(old,o,a,'old'); y2=run(old,o,a,'old again'); print('old vs old max diff',(y1-y2).abs().max().item(),flush=True)
    base=new._slide
    new._slide=torch.compile(base,dynamic=True)
    y3=run(new,n,a,'compiled first'); y4=run(new,n,a,'compiled'); print('compiled vs old',(y4-y1).abs().max().item())
    import cProfile,pstats; pr=cProfile.Profile(); pr.enable(); n.push(a); torch.cuda.synchronize(); pr.disable(); pstats.Stats(pr).sort_stats('tottime').print_stats(9)
