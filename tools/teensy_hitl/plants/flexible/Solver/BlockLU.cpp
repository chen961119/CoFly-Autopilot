#include "BlockLU.h"
namespace tony {
Blocks::Blocks(const TonyAircraft& a):size(a.n/6),index(size*size,-1),derivative(size),rhs(a.n){
    auto connect=[&](int i,int j){
        if(index[i*size+j]<0){index[i*size+j]=int(jac.size());jac.push_back(B::Zero());}
    };
    auto pivot=[&](int i,int j=-1,int k=-1){
        Pivot p{i};connect(i,i);
        for(int v:{j,k})if(v>=0){connect(i,v);connect(v,i);p.nb[p.m++]=v;}
        pivots.push_back(p);
    };
    for(int i=0;i<a.ng;i++){
        pivot(a.pose(i),i);
        derivative[i]=-a.mass[i];
        derivative[a.pose(i)]=-B::Identity();
    }
    for(auto i=a.order.rbegin();i!=a.order.rend() && *i!=a.mid;i++){
        int e=a.edge[*i],b=a.ng+e;
        pivot(*i,a.parent[*i],b);pivot(b,a.parent[*i]);
        derivative[b]=-a.beams[e].length*a.beams[e].C;
    }
    pivot(a.mid);work=jac;
}
void Blocks::solve(const V& residual,double alpha,double beta,V& delta){
    for(size_t i=0;i<jac.size();i++)work[i]=alpha*jac[i];
    for(int i=0;i<size;i++)coefficient(i,i)+=beta*derivative[i];
    rhs=-residual;
    for(const auto& p:pivots){
        int i=p.i;
        PartialPivLU<B> lu(coefficient(i,i));
        auto d=lu.matrixLU().diagonal().cwiseAbs();
        require(d.minCoeff()>1e-15*d.maxCoeff(),"Singular or ill-conditioned block");
        delta.segment<6>(6*i)=lu.solve(rhs.segment<6>(6*i));
        for(int l=0;l<p.m;l++){
            B& factor=coefficient(i,p.nb[l]);
            factor=lu.solve(factor).eval();
        }
        for(int l=0;l<p.m;l++){
            int r=p.nb[l];const B& lower=coefficient(r,i);
            rhs.segment<6>(6*r).noalias()-=lower*delta.segment<6>(6*i);
            for(int j=0;j<p.m;j++)
                coefficient(r,p.nb[j]).noalias()-=lower*coefficient(i,p.nb[j]);
        }
    }
    for(auto p=pivots.rbegin();p!=pivots.rend();++p)for(int j=0;j<p->m;j++){
        int k=p->nb[j];
        delta.segment<6>(6*p->i).noalias()-=coefficient(p->i,k)*delta.segment<6>(6*k);
    }
    require(delta.allFinite(),"Nonfinite linear step");
}
double Blocks::error(const V& res,double alpha,double beta,const V& delta)const {
    V r=res;
    for(int i=0;i<size;i++)for(int j=0;j<size;j++){
        int k=index[i*size+j];if(k<0)continue;
        r.segment<6>(6*i)+=alpha*jac[k]*delta.segment<6>(6*j);
        if(i==j)r.segment<6>(6*i)+=beta*derivative[i]*delta.segment<6>(6*j);
    }
    return r.norm()/std::max(1.,res.norm());
}
M Blocks::full(const TonyAircraft& a,bool dx)const{
    M m=M::Zero(a.n,a.n);
    for(int i=0;i<size;i++)for(int j=0;j<size;j++){
        int k=index[i*size+j];if(k<0||(dx&&i!=j))continue;
        auto& z=dx?derivative[i]:jac[k];
        for(int x=0;x<6;x++)for(int y=0;y<6;y++)m(a.external(i*6+x),a.external(j*6+y))=z(x,y);
    }
    return m;
}
}
