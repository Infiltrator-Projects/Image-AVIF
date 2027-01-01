// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "restore.hpp"
namespace {
static void line_filter(u16 *edge,int step,int size,bool chroma,int level,int sharp,int depth) {
    int scale=1<<(depth-8),bound=128*scale;
    int limit=clamp(level>>((sharp>0)+(sharp>4)),1,sharp?9-sharp:63);
    auto val=[&](int n)->int {return edge[n*step];};
    if(2*mag(val(-1)-val(0))+mag(val(-2)-val(1))/2>(2*(level+2)+limit)*scale)return;
    int dist=size==4?1:chroma?2:3;
    bool flat=size>4;
    for(int i=1;i<=dist;++i) {
        if(mag(val(i)-val(i-1))>limit*scale || mag(val(-i-1)-val(-i))>limit*scale)return;
        if(mag(val(i)-val(0))>scale || mag(val(-i-1)-val(-1))>scale)flat=false;
    }
    if(flat) {
        if(size>=16) {
            dist=6;
            for(int i=4;i<=6;++i)if(mag(val(i)-val(0))>scale || mag(val(-i-1)-val(-1))>scale)dist=3;
        }
        u16 out[12];
        for(int i=-dist;i<dist;++i) {
            int sum=0;
            for(int j=-dist;j<=dist;++j)sum+=(1+(mag(j)<=(dist!=3)))*val(clamp(i+j,-dist-1,dist));
            out[i+dist]=rnd(sum,dist==6?4:3);
        }
        for(int i=-dist;i<dist;++i)edge[i*step]=out[i+dist];
    } else {
        bool high=bigger(mag(val(-1)-val(-2)),mag(val(1)-val(0)))>(level>>4)*scale;
        auto sat=[&](int v){return clamp(v,-bound,bound-1);};
        auto put=[&](int i,int d){edge[i*step]=clamp(val(i)+d,0,2*bound-1);};
        int v=sat(3*(val(0)-val(-1))+(high?sat(val(-2)-val(1)):0));
        int f=sat(v+4)>>3;
        put(0,-f);put(-1,sat(v+3)>>3);
        if(!high){put(1,-rnd(f,1));put(-2,rnd(f,1));}
    }
}
void Decoder::deblock() {
    for(int p=0;p<planes;++p)for(int pass=0;pass<2;++pass) {
        int id=p?p+1:pass, xs=xsub(p),ys=ysub(p);
        if((p && !loop[id]) || (!loop[0] && !loop[1]))continue;
        Plane &a=pl[p];
        int step=pass?a.pitch:1,across=pass?1:a.pitch;
        for(int y=pass*4;(y<<ys)<h;y+=4)for(int x=4-4*pass;(x<<xs)<w;x+=4) {
            int coord=pass?y:x;
            auto dimension=[&](int u,int v){auto &m=a.mark(u,v);return pass?m.th:m.tw;};
            int len=dimension(x,y);
            if(!len || coord%len)continue;
            int prev=dimension(x-(1-pass)*4,y-pass*4);
            int size=smaller(p?8:16,smaller(prev,len));
            if(size<4)continue;
            int cx=(x<<xs)+4*xs,cy=(y<<ys)+4*ys;
            auto strength_at=[&](int u,int v) {
                int level=clamp(loop[id]+cell(u,v).lf[id],0,63);
                return clamp(level+ref_delta*(1<<(level>>5)),0,63);
            };
            int level=strength_at(cx,cy);
            if(!level)level=strength_at(cx-((4-4*pass)<<xs),cy-((4*pass)<<ys));
            if(level)for(int i=0;i<4;++i)line_filter(&a.at(x,y)+i*across,step,size,p,level,sharp,depth);
        }
    }
}
// Measure the energy along the eight candidate directions once per
// 8-by-8 luma block. Chroma reuses the luma direction, adjusted for aspect.
static int orientation(Plane &a,int x,int y,int shift,int &variance) {
    int sums[8][15]{},counts[8][15]{};
    for(int i=0;i<8;++i)for(int j=0;j<8;++j) {
        int v=(a.at(x+j,y+i)>>shift)-128;
        int group[]={i+j,i+j/2,i,3+i-j/2,7+i-j,3+j-i/2,j,j+i/2};
        for(int d=0;d<8;++d){sums[d][group[d]]+=v;++counts[d][group[d]];}
    }
    int cost[8]{},best=0;
    for(int d=0;d<8;++d) {
        for(int k=0;k<15;++k)cost[d]+=sums[d][k]*sums[d][k]*div_table[counts[d][k]];
        if(cost[d]>cost[best])best=d;
    }
    variance=(cost[best]-cost[best^4])>>10;
    return best;
}
int Decoder::enhance() {
    if(!cdef && !lr_size[0])return OK;
    int shift=depth-8;
    Temp tmp(size_t(pl[0].pitch)*pl[0].rows*2);
    if(!tmp.p)return NOMEM;
    auto *out=static_cast<u16*>(tmp.p);
    for(int p=planes-1;p>=0;--p) {
        Plane &a=pl[p];
        int xs=xsub(p),ys=ysub(p);
        if(lr_type[p])memcpy(out,a.samples,size_t(a.pitch)*a.rows*2);
        for(int y=0;y<mh;y+=8)for(int x=0;x<mw;x+=8) {
            int idx=index(x,y)-1;
            if(idx<0 || !strength[idx][p>0])continue;
            if(cell(x,y).skip && cell(x+4,y).skip && cell(x,y+4).skip && cell(x+4,y+4).skip)continue;
            int variance=0,dir=orientation(pl[0],x,y,shift,variance);
            int value=strength[idx][p>0],primary=(value/4)<<shift,secondary=((value&3)+((value&3)==3))<<shift;
            constexpr int rectangular[]={7,0,2,4,5,6,6,6};
            if(!primary)dir=0;
            else if(xs && !ys)dir=rectangular[dir];
            if(!p)primary=variance?rnd(primary*(4+smaller(log2i(variance>>6),12)),4):0;
            int parity=(primary>>shift)&1;
            for(int i=y>>ys;i<(y+8)>>ys;++i)for(int j=x>>xs;j<(x+8)>>xs;++j) {
                int v=a.at(j,i),lo=v,hi=v,sum=0;
                for(int turn=-2;turn<=2;turn+=2) {
                    int angle=(dir+turn)&7,t=turn?secondary:primary;
                    int reduction=bigger(0,damping+shift-(p>0)-log2i(t));
                    for(int k=0;k<2;++k)for(int sign=-1;sign<=1;sign+=2) {
                        int r=i+sign*cdef_directions[angle][k][0],s=j+sign*cdef_directions[angle][k][1];
                        if(r<0 || s<0 || r>=a.high || s>=a.wide)continue;
                        int u=a.at(s,r),diff=mag(u-v);
                        lo=smaller(lo,u);hi=bigger(hi,u);
                        int tap=turn?cdef_sec_taps[parity][k]:cdef_pri_taps[parity][k];
                        sum+=tap*(u>=v?1:-1)*clamp(t-(diff>>reduction),0,diff);
                    }
                }
                out[i*a.pitch+j]=clamp(v+symround(sum,4),lo,hi);
            }
        }
        if(lr_type[p]) {
            int status=restore_plane(p,out);
            if(status!=OK)return status;
            continue;
        }
        for(int y=0;y<mh;y+=8)for(int x=0;x<mw;x+=8) {
            int idx=index(x,y)-1;
            if(idx<0 || !strength[idx][p>0])continue;
            if(cell(x,y).skip && cell(x+4,y).skip && cell(x,y+4).skip && cell(x+4,y+4).skip)continue;
            for(int i=y>>ys;i<(y+8)>>ys;++i)for(int j=x>>xs;j<(x+8)>>xs;++j)
                a.at(j,i)=out[i*a.pitch+j];
        }
    }
    return OK;
}
}
