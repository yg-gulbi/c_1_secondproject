exec(open('cmp.py').read().split("net=ppo.Policy()")[0]); import os
net=ppo.Policy().to(d); net.load_state_dict(torch.load(os.environ['LOG']+'/imitate/imitate.pt',weights_only=True))
with torch.no_grad():
    a=ppo.decode(net(z-z.mean((1,2),keepdim=True),torch.zeros(B,device=d))[0],z.mean((1,2))+2.9); r=[]
    for m in (new,old): ppo.st=m; r.append(ppo.safe(m.Beds(z,WALLS,ps),a.clone()))
    print('safe 결과가 다른 쓸기',(r[0]!=r[1]).any(1).sum().item(),'/',B,'올린 쓸기',(r[1][:,5]!=new.limit(a,new.Gravel(ps,B,d))[:,5]).sum().item())
