#pragma once
// ============================================================================
// sdf_math.h — Shared math types (header-only)
// ============================================================================
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

struct Vec3 {
    float x,y,z;
    Vec3(): x(0),y(0),z(0){}
    Vec3(float a,float b,float c): x(a),y(b),z(c){}
    Vec3 operator+(const Vec3&b)const{return{x+b.x,y+b.y,z+b.z};}
    Vec3 operator-(const Vec3&b)const{return{x-b.x,y-b.y,z-b.z};}
    Vec3 operator*(float s)const{return{x*s,y*s,z*s};}
    Vec3 operator/(float s)const{return{x/s,y/s,z/s};}
    Vec3&operator+=(const Vec3&b){x+=b.x;y+=b.y;z+=b.z;return*this;}
    Vec3&operator-=(const Vec3&b){x-=b.x;y-=b.y;z-=b.z;return*this;}
    float&operator[](int i){return(&x)[i];}
    float operator[](int i)const{return(&x)[i];}
    Vec3 operator-()const{return{-x,-y,-z};}
};
inline Vec3 operator*(float s,const Vec3&v){return v*s;}
inline float dot(const Vec3&a,const Vec3&b){return a.x*b.x+a.y*b.y+a.z*b.z;}
inline Vec3 cross(const Vec3&a,const Vec3&b){return{a.y*b.z-a.z*b.y,a.z*b.x-a.x*b.z,a.x*b.y-a.y*b.x};}
inline float mag2(const Vec3&a){return dot(a,a);}
inline float mag(const Vec3&a){return sqrtf(mag2(a));}
inline Vec3 normalize(const Vec3&a){float m=mag(a);return m>1e-12f?a/m:Vec3(0,0,0);}
inline float dist(const Vec3&a,const Vec3&b){return mag(a-b);}
inline float clampf(float v,float lo,float hi){return fmaxf(lo,fminf(hi,v));}
inline int clampi(int v,int lo,int hi){return v<lo?lo:(v>hi?hi:v);}

struct AABB {
    Vec3 mn, mx;
    AABB():mn(1e30f,1e30f,1e30f),mx(-1e30f,-1e30f,-1e30f){}
    void expand(const Vec3&p){
        mn.x=fminf(mn.x,p.x);mn.y=fminf(mn.y,p.y);mn.z=fminf(mn.z,p.z);
        mx.x=fmaxf(mx.x,p.x);mx.y=fmaxf(mx.y,p.y);mx.z=fmaxf(mx.z,p.z);
    }
    Vec3 center()const{return(mn+mx)*0.5f;}
    Vec3 size()const{return mx-mn;}
    float maxDim()const{Vec3 s=size();return fmaxf(s.x,fmaxf(s.y,s.z));}
    bool contains(const Vec3&p)const{
        return p.x>=mn.x&&p.x<=mx.x&&p.y>=mn.y&&p.y<=mx.y&&p.z>=mn.z&&p.z<=mx.z;
    }
};

// ============================================================================
// MESH
// ============================================================================
struct Tri { unsigned a,b,c; };
struct Mesh {
    std::vector<Vec3> verts;
    std::vector<Tri> tris;
    std::vector<Vec3> tri_normals;
    AABB bounds;

    void computeNormals(){
        tri_normals.resize(tris.size());
        for(size_t i=0;i<tris.size();i++){
            Vec3 e1=verts[tris[i].b]-verts[tris[i].a];
            Vec3 e2=verts[tris[i].c]-verts[tris[i].a];
            tri_normals[i]=normalize(cross(e1,e2));
        }
    }
    void computeBounds(){
        bounds=AABB();
        for(auto&v:verts)bounds.expand(v);
    }
    Vec3 triCenter(int i)const{
        return(verts[tris[i].a]+verts[tris[i].b]+verts[tris[i].c])*(1.0f/3.0f);
    }
    float triArea(int i)const{
        Vec3 e1=verts[tris[i].b]-verts[tris[i].a];
        Vec3 e2=verts[tris[i].c]-verts[tris[i].a];
        return mag(cross(e1,e2))*0.5f;
    }
};

// ============================================================================
// 3D GRID
// ============================================================================
struct Grid3f {
    int ni,nj,nk;
    std::vector<float> d;
    Grid3f():ni(0),nj(0),nk(0){}
    void resize(int i,int j,int k,float v=0){ni=i;nj=j;nk=k;d.assign(i*j*k,v);}
    float&operator()(int i,int j,int k){return d[i+ni*(j+nj*k)];}
    float operator()(int i,int j,int k)const{return d[i+ni*(j+nj*k)];}
};
struct Grid3i {
    int ni,nj,nk;
    std::vector<int> d;
    Grid3i():ni(0),nj(0),nk(0){}
    Grid3i(int i,int j,int k,int v=0):ni(i),nj(j),nk(k),d(i*j*k,v){}
    int&operator()(int i,int j,int k){return d[i+ni*(j+nj*k)];}
    int operator()(int i,int j,int k)const{return d[i+ni*(j+nj*k)];}
};
