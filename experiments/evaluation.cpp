// Reference HOCBF controller and continuous-time trajectory scoring.
// The proposed controller is implemented separately in the deployed native kernel.
#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace {
struct V { double x{}, y{}; };
V operator+(V a,V b) { return {a.x+b.x,a.y+b.y}; }
V operator-(V a,V b) { return {a.x-b.x,a.y-b.y}; }
V operator*(double s,V a) { return {s*a.x,s*a.y}; }
double dot(V a,V b) { return a.x*b.x+a.y*b.y; }
double norm(V a) { return std::hypot(a.x,a.y); }
V clip(V a,double r) { double size=norm(a); return size>r ? (r/size)*a : a; }
V pos(const double *x,int i) { return {x[4*i],x[4*i+1]}; }
V vel(const double *x,int i) { return {x[4*i+2],x[4*i+3]}; }
V vec(const double *x,int i) { return {x[2*i],x[2*i+1]}; }
struct Row { int i,j; V normal; double rhs,correction{}; };
void disc_row(std::vector<Row>& rows,int i,int j,V p,V v,double d,double lambda) {
    double rhs=-dot(v,v)-2*lambda*dot(p,v)-0.5*lambda*lambda*(dot(p,p)-d*d);
    rows.push_back({i,j,p,rhs});
}

// On a zero-order hold, squared distance is quartic. Partition its cubic
// derivative at all turning points to bracket every interior local minimum.
double closest(V p,V v,V a,double dt) {
    auto distance=[&](double t){return norm(p+t*v+(0.5*t*t)*a);};
    const double c0=dot(p,v),c1=dot(v,v)+dot(p,a),c2=1.5*dot(v,a),c3=0.5*dot(a,a);
    auto deriv=[&](double t){return ((c3*t+c2)*t+c1)*t+c0;};
    double split[4]={0,dt,0,0}; int k=2;
    auto consider=[&](double x){if (x>0 && x<dt) split[k++]=x;};
    if (c3>1e-20) {
        const double disc=4*c2*c2-12*c3*c1;
        if (disc>=0) { consider((-2*c2-std::sqrt(disc))/(6*c3)); consider((-2*c2+std::sqrt(disc))/(6*c3)); }
    } else if (std::abs(c2)>1e-20) consider(-c1/(2*c2));
    std::sort(split,split+k);
    double best=std::min(distance(0),distance(dt));
    for (int j=1;j<k;j++) {
        double l=split[j-1],r=split[j];
        best=std::min(best,distance(r));
        if (deriv(l)<0 && deriv(r)>0) {
            for (int it=0;it<44;it++) { double m=(l+r)/2; if (deriv(m)>0) r=m; else l=m; }
            best=std::min(best,distance((l+r)/2));
        }
    }
    return best;
}
}

extern "C" int vanilla(int n,const double *estimate,const double *actual,const double *desired,
    int m,const double *obs,const double *bounds,double dt,double A,double speed,double radius,
    double margin,double lambda,double *out) {
    std::vector<Row> rows;
    std::vector<V> u(n), corr_a(n),corr_v(n);
    for (int i=0;i<n;i++) {
        V p=pos(estimate,i),v=vel(estimate,i);
        u[i]=vec(desired,i);
        for(int j=0;j<i;j++) disc_row(rows,i,j,p-pos(estimate,j),v-vel(estimate,j),2*radius+margin,lambda);
        for(int j=0;j<m;j++) disc_row(rows,i,-1,p-V{obs[3*j],obs[3*j+1]},v,radius+obs[3*j+2]+margin,lambda);
        V normals[4]={{1,0},{-1,0},{0,1},{0,-1}};
        double gaps[4]={p.x-bounds[0],bounds[1]-p.x,p.y-bounds[2],bounds[3]-p.y};
        for(int j=0;j<4;j++) rows.push_back({i,-1,normals[j],-2*lambda*dot(normals[j],v)-lambda*lambda*(gaps[j]-radius-margin)});
    }
    // Dykstra projects onto the intersection of linear HOCBF rows and two
    // Euclidean actuator balls per robot. Infeasible/unfinished projections
    // trigger a matched bounded brake and are counted explicitly.
    bool ok=false;
    for (int sweep=0;sweep<100;sweep++) {
        auto before=u;
        for (auto& row:rows) {
            V rel=row.j<0?u[row.i]:u[row.i]-u[row.j];
            const double nn=dot(row.normal,row.normal)*(row.j<0?1:2);
            if (nn<1e-18) continue;
            const double new_c=std::min(0.,(dot(rel,row.normal)+row.correction*nn-row.rhs)/nn);
            V step=(row.correction-new_c)*row.normal;
            u[row.i]=u[row.i]+step;
            if(row.j>=0) u[row.j]=u[row.j]-step;
            row.correction=new_c;
        }
        double change=0,violation=0;
        for (int i=0;i<n;i++) {
            V y=u[i]+corr_a[i]; u[i]=clip(y,A); corr_a[i]=y-u[i];
            V center=(-1./dt)*vel(actual,i);
            y=u[i]+corr_v[i]; u[i]=center+clip(y-center,speed/dt); corr_v[i]=y-u[i];
            change=std::max(change,norm(u[i]-before[i]));
            violation=std::max(violation,norm(u[i])-A);
        }
        if (change<1e-7 || sweep==99) {
            for (auto& row:rows) {
                V rel=row.j<0?u[row.i]:u[row.i]-u[row.j];
                violation=std::max(violation,row.rhs-dot(row.normal,rel));
            }
            if(violation<1e-6) {ok=true;break;}
        }
    }
    for(int i=0;i<n;i++) {
        if (!ok) u[i]=(-1./std::max(dt,speed/A))*vel(actual,i);
        out[2*i]=u[i].x; out[2*i+1]=u[i].y;
    }
    return ok;
}

extern "C" void swept(int n,const double *state,const double *u,int m,const double *obs,
    const double *bounds,double radius,double dt,double *out) {
    double pair=std::numeric_limits<double>::infinity(), all=pair;
    for(int i=0;i<n;i++) {
        V p=pos(state,i),v=vel(state,i),a=vec(u,i);
        for(int j=0;j<i;j++) pair=std::min(pair,closest(p-pos(state,j),v-vel(state,j),a-vec(u,j),dt)-2*radius);
        for(int j=0;j<m;j++) all=std::min(all,closest(p-V{obs[3*j],obs[3*j+1]},v,a,dt)-radius-obs[3*j+2]);
        auto wall=[&](double initial,double velocity,double acceleration) {
            auto eval=[&](double t){return initial+velocity*t+.5*acceleration*t*t-radius;};
            all=std::min({all,eval(0),eval(dt)});
            if(acceleration>0) all=std::min(all,eval(std::clamp(-velocity/acceleration,0.,dt)));
        };
        wall(p.x-bounds[0],v.x,a.x); wall(bounds[1]-p.x,-v.x,-a.x);
        wall(p.y-bounds[2],v.y,a.y); wall(bounds[3]-p.y,-v.y,-a.y);
    }
    out[0]=std::min(all,pair); out[1]=pair;
}
