// Orthographic and pinhole CPU renderer for FreeCAD triangles. No display server.
// Adapted from the SO-ARM101 turntable guide.
// stdin = binary float32 records [p0,p1,p2,linear RGB]. stdout = RGB bytes.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <thread>
#include <vector>
#include <atomic>
using namespace std;
struct V {
    float x,y,z;
    float at(int a) const {return a==0?x:a==1?y:z;}
    V operator+(V p)const{return {x+p.x,y+p.y,z+p.z};}
    V operator-(V p)const{return {x-p.x,y-p.y,z-p.z};}
    V operator*(float k)const{return {x*k,y*k,z*k};}
    V operator*(V p)const{return {x*p.x,y*p.y,z*p.z};}
    V inv() const{return {1/x,1/y,1/z};}
    float dot(V p)const{return x*p.x+y*p.y+z*p.z;}
    V cross(V p)const{return {y*p.z-z*p.y,z*p.x-x*p.z,x*p.y-y*p.x};}
    V unit()const{return *this*(1/sqrtf(dot(*this)));}
};
V lo(V a,V b){return {min(a.x,b.x),min(a.y,b.y),min(a.z,b.z)};}
V hi(V a,V b){return {max(a.x,b.x),max(a.y,b.y),max(a.z,b.z)};}
struct Tri{V a,e,f,c,n,mid;};
struct Node{V l,h;int first,last,left,right,axis;};
vector<Tri> tris;
vector<Node> tree;
int build(int first,int last){
    V l{1e6,1e6,1e6},h=l*(-1);
    for(int i=first;i<last;++i){
        auto &t=tris[i];
        for(V p:{t.a,t.a+t.e,t.a+t.f}) l=lo(l,p),h=hi(h,p);
    }
    int id=tree.size();
    tree.push_back({l,h,first,last,0,0,0});
    if(last-first>6){
        V size=h-l;
        int k=size.x>size.y?0:1;
        if(size.z>size.at(k)) k=2;
        int m=(first+last)/2;
        nth_element(tris.begin()+first,tris.begin()+m,tris.begin()+last,
                    [k](auto &a,auto &b){return a.mid.at(k)<b.mid.at(k);});
        int a=build(first,m),b=build(m,last);
        tree[id].left=a;tree[id].right=b;tree[id].axis=k;
    }
    return id;
}
struct Ray{
    V p,d,inv;
    float t;
    int hit=-1;
    Ray(V o,V dir,float far):p(o),d(dir),inv(dir.inv()),t(far){}
    void trace(int id){
        auto &b=tree[id];
        V u=(b.l-p)*inv,v=(b.h-p)*inv,a=lo(u,v),z=hi(u,v);
        if(max(max(a.x,a.y),max(a.z,0.f))>min(min(z.x,z.y),min(z.z,t))+.0001f)return;
        if(b.left){
            // Nearer half first, so later boxes are rejected early.
            bool flip=d.at(b.axis)<0;
            trace(flip?b.right:b.left);trace(flip?b.left:b.right);return;
        }
        for(int i=b.first;i<b.last;++i){
            auto &f=tris[i];V q=d.cross(f.f);
            float det=q.dot(f.e);
            if(fabsf(det)<1e-9f)continue;
            V s=p-f.a;
            float x=s.dot(q)/det;
            if(x<0||x>1)continue;
            V r=s.cross(f.e);
            float y=d.dot(r)/det;
            if(y<0||x+y>1)continue;
            float h=f.f.dot(r)/det;
            if(h>.0001f && h<t)hit=i,t=h;
        }
    }
};
struct RNG{
    unsigned s;
    float next(){s^=s<<13;s^=s>>17;s^=s<<5;return (s>>8)*(1.f/16777216.f);}
};
const V up{0,0,1},white{1,1,1};
V render(V origin,V eye,int count,RNG &rng){
    Ray ray(origin,eye*(-1),1e5);ray.trace(0);
    bool ground=ray.hit<0;
    if(count==0)return ground?V{0,0,0}:tris[ray.hit].c;
    if(ground)return {1,1,1};    // The guide makes the background transparent.
    V n=ground?up:tris[ray.hit].n;
    if(n.dot(eye)<0)n=n*(-1);
    V p=origin-eye*(ground?origin.z/eye.z:ray.t);
    // Put the ray origin back on the plane of skinny CAD triangles.
    if(!ground)p=p+n*n.dot(tris[ray.hit].a-p);
    V base=ground?V{.888f,.926f,.956f}:tris[ray.hit].c;
    V tan=n.cross(fabsf(n.z)>.8f?V{1,0,0}:up).unit(),bit=n.cross(tan);
    V right=up.cross(eye).unit();
    V light=(up*.92f-right*.74f+eye*.35f).unit();
    V halfv=(light+eye).unit();
    float occ=0,shade=0,phase=rng.next();
    for(int k=0;k<count;++k){
        float u=(k+rng.next())/count,angle=6.283185f*(phase+.618034f*k);
        V disc=(tan*cosf(angle)+bit*sinf(angle))*sqrtf(u);
        float range=ground?25:16;
        Ray ao(p+n*.008f,disc+n*sqrtf(1-u),range);ao.trace(0);
        occ+=1-ao.t/range;
        Ray shadow(p+n*.008f,(light+disc*.56f).unit(),ground?65:100);
        if(n.dot(shadow.d)>0)shadow.trace(0);
        shade+=shadow.hit>=0?(ground?1-shadow.t/65:1):0;
    }
    occ/=count;shade/=count;
    if(ground)return base*(1-.49f*occ-.18f*shade);
    float diffuse=.42f+.15f*n.z+.56f*max(0.f,n.dot(light))*(1-shade);
    float gloss=.076f*powf(max(0.f,n.dot(halfv)),20)*(1-shade)+.048f*powf(1-n.dot(eye),3);
    return (base*diffuse+white*gloss)*powf(1-.88f*occ,1.6f);
}
int main(int argc,char**argv){
    bool perspective=argc==14;
    bool window=argc==11;    // Optional view center and scale, else fit to the scene
    if(!perspective && !window && argc!=8)return 1;
    V camera{};
    float focal=1,cx=0,cy=0;
    if(perspective){
        camera={float(atof(argv[8])),float(atof(argv[9])),float(atof(argv[10]))};
        focal=atof(argv[11]);cx=atof(argv[12]);cy=atof(argv[13]);
    }
    int w=atoi(argv[1]),h=atoi(argv[2]),samples=atoi(argv[3]);
    V eye=V{float(atof(argv[4])),float(atof(argv[5])),float(atof(argv[6]))}.unit();
    V right=up.cross(eye).unit(),vert=eye.cross(right);
    V a[4],low{1e6,1e6,1e6},high=low*(-1);
    while(fread(a,sizeof(V),4,stdin)==4){
        V e=a[1]-a[0],f=a[2]-a[0],n=e.cross(f);
        if(n.dot(n)<1e-16)continue;
        tris.push_back({a[0],e,f,a[3],n.unit(),(a[0]+a[1]+a[2])*(1.f/3)});
        for(int j=0;j<3;++j){
            V b{a[j].dot(right),a[j].dot(vert),0};low=lo(low,b);high=hi(high,b);
        }
    }
    if(tris.empty())return 2;
    build(0,tris.size());
    V center=(low+high)*.5f;
    float scale=max((high.x-low.x)/w,(high.y-low.y)/h)*atof(argv[7]);
    if(window)center={float(atof(argv[8])),float(atof(argv[9])),0},scale=atof(argv[10]);
    vector<unsigned char> out(w*h*3);
    atomic<int> row(0);
    auto worker=[&](){
        while(true){
            int j=row++;if(j>=h)return;
            for(int i=0;i<w;++i){
                RNG rng{unsigned(1+i+w*j)*2654435761u};
                V p=eye*300+right*(center.x+scale*(i+.5f-w*.5f))+vert*(center.y+scale*(h*.5f-j-.5f));
                V dir=eye;
                if(perspective){
                    p=camera;
                    dir=(eye*focal-right*(i+.5f-cx)+vert*(j+.5f-cy)).unit();
                }
                V c=render(p,dir,samples,rng);
                for(int k=0;k<3;++k)out[3*(j*w+i)+k]=roundf(255*powf(clamp(c.at(k),0.f,1.f),1/2.2f));
            }
        }
    };
    vector<thread> pool;
    for(unsigned i=0;i<clamp(thread::hardware_concurrency(),2u,10u);++i)pool.emplace_back(worker);
    for(auto &t:pool)t.join();
    fwrite(out.data(),1,out.size(),stdout);
}
