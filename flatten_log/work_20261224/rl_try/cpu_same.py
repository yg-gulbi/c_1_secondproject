exec(open('cmp.py').read().split("net=ppo.Policy()")[0].replace("'cuda'","'cpu'"))
net=ppo.Policy()
with torch.no_grad():
    a=ppo.decode(net(z-z.mean((1,2),keepdim=True),torch.zeros(B))[0],z.mean((1,2))+2.9)
    print('CPU bitwise same',torch.equal(new.Beds(z,WALLS,ps).push(a).map,old.Beds(z,WALLS,ps).push(a).map))
