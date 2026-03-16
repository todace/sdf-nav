// ============================================================================
// sdf_builder.cpp — SDF construction (Batty/Bridson fast-sweep + parity sign)
// ============================================================================
#include "sdf_builder.h"
#include <cmath>
#include <cstdio>

#ifdef _OPENMP
#include <omp.h>
#endif

static float ptSegDist(const Vec3&x0,const Vec3&x1,const Vec3&x2){
    Vec3 dx=x2-x1;double m=mag2(dx);
    float s=clampf((float)(dot(x2-x0,dx)/m),0,1);
    return dist(x0,s*x1+(1-s)*x2);
}
static float ptTriDist(const Vec3&x0,const Vec3&x1,const Vec3&x2,const Vec3&x3){
    Vec3 x13=x1-x3,x23=x2-x3,x03=x0-x3;
    float m13=mag2(x13),m23=mag2(x23),dd=dot(x13,x23);
    float inv=1.f/fmaxf(m13*m23-dd*dd,1e-30f);
    float a=dot(x13,x03),b=dot(x23,x03);
    float w23=inv*(m23*a-dd*b),w31=inv*(m13*b-dd*a),w12=1-w23-w31;
    if(w23>=0&&w31>=0&&w12>=0)return dist(x0,w23*x1+w31*x2+w12*x3);
    if(w23>0)return fminf(ptSegDist(x0,x1,x2),ptSegDist(x0,x1,x3));
    if(w31>0)return fminf(ptSegDist(x0,x1,x2),ptSegDist(x0,x2,x3));
    return fminf(ptSegDist(x0,x1,x3),ptSegDist(x0,x2,x3));
}
static void chkNb(const Mesh&mesh,Grid3f&phi,Grid3i&ct,const Vec3&gx,
                   int i0,int j0,int k0,int i1,int j1,int k1){
    if(ct(i1,j1,k1)>=0){
        auto&t=mesh.tris[ct(i1,j1,k1)];
        float d=ptTriDist(gx,mesh.verts[t.a],mesh.verts[t.b],mesh.verts[t.c]);
        if(d<phi(i0,j0,k0)){phi(i0,j0,k0)=d;ct(i0,j0,k0)=ct(i1,j1,k1);}
    }
}
static void sweep(const Mesh&mesh,Grid3f&phi,Grid3i&ct,const Vec3&org,float dx,int di,int dj,int dk){
    int i0,i1,j0,j1,k0,k1;
    if(di>0){i0=1;i1=phi.ni;}else{i0=phi.ni-2;i1=-1;}
    if(dj>0){j0=1;j1=phi.nj;}else{j0=phi.nj-2;j1=-1;}
    if(dk>0){k0=1;k1=phi.nk;}else{k0=phi.nk-2;k1=-1;}
    for(int k=k0;k!=k1;k+=dk)for(int j=j0;j!=j1;j+=dj)for(int i=i0;i!=i1;i+=di){
        Vec3 gx(i*dx+org.x,j*dx+org.y,k*dx+org.z);
        chkNb(mesh,phi,ct,gx,i,j,k,i-di,j,k);
        chkNb(mesh,phi,ct,gx,i,j,k,i,j-dj,k);
        chkNb(mesh,phi,ct,gx,i,j,k,i-di,j-dj,k);
        chkNb(mesh,phi,ct,gx,i,j,k,i,j,k-dk);
        chkNb(mesh,phi,ct,gx,i,j,k,i-di,j,k-dk);
        chkNb(mesh,phi,ct,gx,i,j,k,i,j-dj,k-dk);
        chkNb(mesh,phi,ct,gx,i,j,k,i-di,j-dj,k-dk);
    }
}
static int orient2d(double x1,double y1,double x2,double y2,double&tsa){
    tsa=y1*x2-x1*y2;
    if(tsa>0)return 1;if(tsa<0)return-1;
    if(y2>y1)return 1;if(y2<y1)return-1;
    if(x1>x2)return 1;if(x1<x2)return-1;return 0;
}
static bool ptInTri2d(double x0,double y0,double x1,double y1,double x2,double y2,
                      double x3,double y3,double&a,double&b,double&c){
    x1-=x0;x2-=x0;x3-=x0;y1-=y0;y2-=y0;y3-=y0;
    int sa=orient2d(x2,y2,x3,y3,a);if(!sa)return false;
    int sb=orient2d(x3,y3,x1,y1,b);if(sb!=sa)return false;
    int sc=orient2d(x1,y1,x2,y2,c);if(sc!=sa)return false;
    double s=a+b+c;a/=s;b/=s;c/=s;return true;
}

void buildSDF(const Mesh&mesh,const Vec3&org,float dx,int ni,int nj,int nk,Grid3f&phi,int sweepPasses){
    phi.resize(ni,nj,nk,(ni+nj+nk)*dx);
    Grid3i ct(ni,nj,nk,-1);
    Grid3i ic(ni,nj,nk,0);

    #ifdef _OPENMP
    // Parallel triangle rasterization with thread-local min-distance tracking
    int ntris = (int)mesh.tris.size();
    #pragma omp parallel
    {
        // Thread-local copies
        std::vector<float> local_phi(phi.d);
        std::vector<int> local_ct(ct.d);
        std::vector<int> local_ic(ic.d.size(), 0);

        #pragma omp for schedule(dynamic, 16)
        for(int t=0;t<ntris;t++){
            auto&tri=mesh.tris[t];
            const Vec3&xp=mesh.verts[tri.a],&xq=mesh.verts[tri.b],&xr=mesh.verts[tri.c];
            double fp[3]={(xp.x-org.x)/dx,(xp.y-org.y)/dx,(xp.z-org.z)/dx};
            double fq[3]={(xq.x-org.x)/dx,(xq.y-org.y)/dx,(xq.z-org.z)/dx};
            double fr[3]={(xr.x-org.x)/dx,(xr.y-org.y)/dx,(xr.z-org.z)/dx};
            int eb=1;
            int i0=clampi((int)(fminf(fp[0],fminf(fq[0],fr[0])))-eb,0,ni-1);
            int i1=clampi((int)(fmaxf(fp[0],fmaxf(fq[0],fr[0])))+eb+1,0,ni-1);
            int j0=clampi((int)(fminf(fp[1],fminf(fq[1],fr[1])))-eb,0,nj-1);
            int j1=clampi((int)(fmaxf(fp[1],fmaxf(fq[1],fr[1])))+eb+1,0,nj-1);
            int k0=clampi((int)(fminf(fp[2],fminf(fq[2],fr[2])))-eb,0,nk-1);
            int k1=clampi((int)(fmaxf(fp[2],fmaxf(fq[2],fr[2])))+eb+1,0,nk-1);
            for(int k=k0;k<=k1;k++)for(int j=j0;j<=j1;j++)for(int i=i0;i<=i1;i++){
                Vec3 gx(i*dx+org.x,j*dx+org.y,k*dx+org.z);
                float d=ptTriDist(gx,xp,xq,xr);
                int idx=i+ni*(j+nj*k);
                if(d<local_phi[idx]){local_phi[idx]=d;local_ct[idx]=(int)t;}
            }
            int jj0=clampi((int)ceil(fminf(fp[1],fminf(fq[1],fr[1]))),0,nj-1);
            int jj1=clampi((int)floor(fmaxf(fp[1],fmaxf(fq[1],fr[1]))),0,nj-1);
            int kk0=clampi((int)ceil(fminf(fp[2],fminf(fq[2],fr[2]))),0,nk-1);
            int kk1=clampi((int)floor(fmaxf(fp[2],fmaxf(fq[2],fr[2]))),0,nk-1);
            for(int k=kk0;k<=kk1;k++)for(int j=jj0;j<=jj1;j++){
                double a,b,c;
                if(ptInTri2d(j,k,fp[1],fp[2],fq[1],fq[2],fr[1],fr[2],a,b,c)){
                    double fi=a*fp[0]+b*fq[0]+c*fr[0];
                    int ii=(int)ceil(fi);
                    if(ii<0)++local_ic[0+ni*(j+nj*k)];else if(ii<ni)++local_ic[ii+ni*(j+nj*k)];
                }
            }
        }

        // Merge thread-local results
        #pragma omp critical
        {
            int total = ni*nj*nk;
            for(int idx=0;idx<total;idx++){
                if(local_phi[idx]<phi.d[idx]){
                    phi.d[idx]=local_phi[idx];
                    ct.d[idx]=local_ct[idx];
                }
                ic.d[idx]+=local_ic[idx];
            }
        }
    }
    #else
    for(size_t t=0;t<mesh.tris.size();t++){
        auto&tri=mesh.tris[t];
        const Vec3&xp=mesh.verts[tri.a],&xq=mesh.verts[tri.b],&xr=mesh.verts[tri.c];
        double fp[3]={(xp.x-org.x)/dx,(xp.y-org.y)/dx,(xp.z-org.z)/dx};
        double fq[3]={(xq.x-org.x)/dx,(xq.y-org.y)/dx,(xq.z-org.z)/dx};
        double fr[3]={(xr.x-org.x)/dx,(xr.y-org.y)/dx,(xr.z-org.z)/dx};
        int eb=1;
        int i0=clampi((int)(fminf(fp[0],fminf(fq[0],fr[0])))-eb,0,ni-1);
        int i1=clampi((int)(fmaxf(fp[0],fmaxf(fq[0],fr[0])))+eb+1,0,ni-1);
        int j0=clampi((int)(fminf(fp[1],fminf(fq[1],fr[1])))-eb,0,nj-1);
        int j1=clampi((int)(fmaxf(fp[1],fmaxf(fq[1],fr[1])))+eb+1,0,nj-1);
        int k0=clampi((int)(fminf(fp[2],fminf(fq[2],fr[2])))-eb,0,nk-1);
        int k1=clampi((int)(fmaxf(fp[2],fmaxf(fq[2],fr[2])))+eb+1,0,nk-1);
        for(int k=k0;k<=k1;k++)for(int j=j0;j<=j1;j++)for(int i=i0;i<=i1;i++){
            Vec3 gx(i*dx+org.x,j*dx+org.y,k*dx+org.z);
            float d=ptTriDist(gx,xp,xq,xr);
            if(d<phi(i,j,k)){phi(i,j,k)=d;ct(i,j,k)=(int)t;}
        }
        int jj0=clampi((int)ceil(fminf(fp[1],fminf(fq[1],fr[1]))),0,nj-1);
        int jj1=clampi((int)floor(fmaxf(fp[1],fmaxf(fq[1],fr[1]))),0,nj-1);
        int kk0=clampi((int)ceil(fminf(fp[2],fminf(fq[2],fr[2]))),0,nk-1);
        int kk1=clampi((int)floor(fmaxf(fp[2],fmaxf(fq[2],fr[2]))),0,nk-1);
        for(int k=kk0;k<=kk1;k++)for(int j=jj0;j<=jj1;j++){
            double a,b,c;
            if(ptInTri2d(j,k,fp[1],fp[2],fq[1],fq[2],fr[1],fr[2],a,b,c)){
                double fi=a*fp[0]+b*fq[0]+c*fr[0];
                int ii=(int)ceil(fi);
                if(ii<0)++ic(0,j,k);else if(ii<ni)++ic(ii,j,k);
            }
        }
    }
    #endif

    for(int p=0;p<sweepPasses;p++){
        sweep(mesh,phi,ct,org,dx,+1,+1,+1);sweep(mesh,phi,ct,org,dx,-1,-1,-1);
        sweep(mesh,phi,ct,org,dx,+1,+1,-1);sweep(mesh,phi,ct,org,dx,-1,-1,+1);
        sweep(mesh,phi,ct,org,dx,+1,-1,+1);sweep(mesh,phi,ct,org,dx,-1,+1,-1);
        sweep(mesh,phi,ct,org,dx,+1,-1,-1);sweep(mesh,phi,ct,org,dx,-1,+1,+1);
    }
    for(int k=0;k<nk;k++)for(int j=0;j<nj;j++){
        int tc=0;
        for(int i=0;i<ni;i++){tc+=ic(i,j,k);if(tc%2==1)phi(i,j,k)=-phi(i,j,k);}
    }
}
