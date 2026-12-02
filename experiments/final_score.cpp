// Reuse the archived quartic zero-order-hold scorer verbatim. Expose all
// six pair minima for the four-robot route contract in one crossing of the ABI.
#include "evaluation.cpp"
extern "C" void route_score(const double *state,const double *u,int m,const double *obs,
                            const double *bounds,double radius,double dt,double *out) {
    swept(4,state,u,m,obs,bounds,radius,dt,out);
    int k=2;
    for(int i=0;i<4;i++) for(int j=i+1;j<4;j++)
        out[k++]=closest(pos(state,i)-pos(state,j),vel(state,i)-vel(state,j),
                         vec(u,i)-vec(u,j),dt)-2*radius;
}
