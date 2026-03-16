// ============================================================================
// obj_loader.cpp — OBJ file I/O
// ============================================================================
#include "obj_loader.h"
#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>

bool loadOBJ(const char*path,Mesh&m){
    std::ifstream f(path);
    if(!f)return false;
    std::string line;
    while(std::getline(f,line)){
        if(line.size()<2)continue;
        if(line[0]=='v'&&line[1]==' '){
            Vec3 v;
            sscanf(line.c_str()+2,"%f %f %f",&v.x,&v.y,&v.z);
            m.verts.push_back(v);
        }else if(line[0]=='f'&&line[1]==' '){
            std::istringstream ss(line.substr(2));
            std::string tok;
            std::vector<unsigned>fi;
            while(ss>>tok){
                fi.push_back((unsigned)std::stoi(tok.substr(0,tok.find('/')))-1);
            }
            for(size_t i=1;i+1<fi.size();i++)
                m.tris.push_back({fi[0],fi[i],fi[i+1]});
        }
    }
    m.computeBounds();
    m.computeNormals();
    return!m.verts.empty();
}

bool saveOBJ(const char*path,const Mesh&m){
    std::ofstream f(path);
    if(!f)return false;
    for(auto&v:m.verts)
        f<<"v "<<v.x<<" "<<v.y<<" "<<v.z<<"\n";
    for(auto&t:m.tris)
        f<<"f "<<(t.a+1)<<" "<<(t.b+1)<<" "<<(t.c+1)<<"\n";
    return true;
}
