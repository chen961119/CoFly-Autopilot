#include "../cases/TonyAircraft.h"
namespace tony {
void TonyAircraft::simpleFEM(){
    for(auto& b:beams)for(int k=0;k<2;k++)
        mass[b.node[k]].noalias()+=b.T[k]*(b.mass*(.5*b.length))*b.T[k].transpose();
    for(auto& m:mass) {
        m=((m+m.transpose())*.5).eval();
        require(m.llt().info()==Success,"Non-positive nodal mass");
    }
    parent.assign(ng,-1);edge.assign(ng,-1);parent[mid]=mid;order={mid};
    for(size_t j=0;j<order.size();++j)for(int e=0;e<ne;e++){
        auto b=beams[e].node;
        int v=b[0]==order[j]?b[1]:b[1]==order[j]?b[0]:-1;
        if(v>=0&&parent[v]<0){
            parent[v]=order[j];edge[v]=e;order.push_back(v);
        }
    }
    require(int(order.size())==ng,"Disconnected beam tree");
    for(int j=0;j<count;j++)
        require(std::abs(xyz[engine(j)].x()-1.5*(j-count/2))<1e-12,"Engine ordering");
}
}
