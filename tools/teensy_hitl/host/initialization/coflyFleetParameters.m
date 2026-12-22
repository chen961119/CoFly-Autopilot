function f=coflyFleetParameters(template,n)
% A 在中心，B/D/F 向左，C/E/G 向右。外侧节点复用同侧机体与滚转铰链参数。
p=template.P3;
assert(p.N==3 && all(p.mode(2:3)==1),'Expected a three-body roll-hinge template')
role=[1 2+mod(0:n-2,2)];
q=struct('N',n,'m',n-1,'n',n+5,'gNED',p.gNED);
q.parent=[0 max(1,(2:n)-2)];
q.joint_start=0:n-1;
q.active_axis=1:2:2*(n-1);
for field={'side','mode','dof','mass'}
    name=field{1};
    q.(name)=p.(name)(role);
end
q.inertia=p.inertia(:,:,role);
q.r_parent=p.r_parent(:,role);
q.r_child=p.r_child(:,role);
q.Mblk=zeros(6*n);
for k=1:n
    dst=6*(k-1)+(1:6); src=6*(role(k)-1)+(1:6);
    q.Mblk(dst,dst)=p.Mblk(src,src);
end
axes=reshape((1:2)'+2*(role(2:end)-2),[],1);
q.k_full=p.k_full(axes);
q.eta0_full=p.eta0_full(axes);
idx=[1:6 5+role(2:end)];
wrench=reshape(template.External3,6,[]);
f=struct('P3',q,'Aero3',template.Aero3,'Rho3',template.Rho3,'Linear3',template.Linear3,...
    'External3',reshape(wrench(:,role),[],1),'X03',reshape(template.X03([idx idx+8]),[],1));
end
