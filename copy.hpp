// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "residual.hpp"
namespace {
// Only within-picture prediction is used. Vectors are in full luma
// samples. Equal vectors from different neighbours share one score.
int Decoder::vector_for(Block &b) {
    struct Candidate {int dx,dy,score;} list[8]{};
    int used=0;
    auto add=[&](int x,int y,int weight) {
        if(x<xmin || y<ymin || x>=xmax || y>=ymax)return;
        auto &v=cell(x,y);
        if(!v.copy)return;
        for(int i=0;i<used;++i)if(list[i].dx==v.dx && list[i].dy==v.dy) {
            list[i].score+=weight;return;
        }
        if(used<8)list[used++]={v.dx,v.dy,weight};
    };
    auto search=[&](int distance,bool row){
        int length=row?b.bw:b.bh;
        for(int i=0;i<smaller(64,length);) {
            int u=b.x+(row?i:-4*distance),v=b.y+(row?-4*distance:i);
            if(distance>1) {u|=4;v|=4;}
            if(u<xmin || v<ymin || u>=xmax || v>=ymax)break;
            auto &neighbour=cell(u,v);
            int step=smaller(length,int(row?neighbour.bw:neighbour.bh));
            step=bigger(step,length>=64?16:distance>1?8:4);
            add(u,v,step/2);
            i+=step;
        }
    };
    search(1,true);search(1,false);
    if(bigger(b.bw,b.bh)<=64)add(b.x+b.bw,b.y-4,4);
    for(int i=0;i<used;++i)list[i].score+=640;
    add(b.x-4,b.y-4,4);
    search(3,true);search(3,false);
    if(b.bh>4)search(5,true);
    if(b.bw>4)search(5,false);
    int best=0;
    for(int i=1;i<used;++i)if(list[i].score>list[best].score)best=i;
    int dx=used?clamp(list[best].dx,-b.x-b.bw-16,mw-b.x+16):b.y-ymin<sb?-sb-256:0;
    int dy=used?clamp(list[best].dy,-b.y-b.bh-16,mh-b.y+16):b.y-ymin<sb?0:-sb;
    auto component=[&](int p) {
        int neg=e(model.mv_sign[p]),cl=e(model.mv_class[p]);
        int v=cl?1<<cl:e(model.mv_class0_bit[p]);
        for(int i=0;i<cl;++i)v+=e(model.mv_bit[p][i])<<i;
        return neg?-v-1:v+1;
    };
    int joint=e(model.mv_joint);
    if(joint&2)dy+=component(0);
    if(joint&1)dx+=component(1);
    int u=b.x+dx,v=b.y+dy;
    if(u<xmin || v<ymin || u+b.bw>xmax || v+b.bh>ymax ||
       (v+b.bh>b.y && u+b.bw>b.x))return BAD;
    b.dx=dx; b.dy=dy;
    return OK;
}
int Decoder::copy_samples(Block &b,int p) {
    int xs=xsub(p),ys=ysub(p),x0=(b.x>>xs)&~3,y0=(b.y>>ys)&~3;
    int cols=bigger(4,b.bw>>xs),rows=bigger(4,b.bh>>ys);
    int dx=b.dx>>xs,dy=b.dy>>ys,fx=b.dx&xs,fy=b.dy&ys;
    Plane &a=pl[p];
    if(x0+dx<a.left || y0+dy<a.top || x0+dx+cols+fx>(xmax>>xs) ||
        y0+dy+rows+fy>(ymax>>ys))return BAD;
    for(int y=y0;y<y0+rows;++y)for(int x=x0;x<x0+cols;++x) {
        int u=x+dx,v=y+dy;
        if(!a.ready(u,v) || !a.ready(u+fx,v+fy))return BAD;
        a.at(x,y)=(a.at(u,v)+a.at(u+fx,v)+a.at(u,v+fy)+a.at(u+fx,v+fy)+2)>>2;
    }
    return OK;
}
void Decoder::copy_tree(Block &b,int x,int y,int tw,int th,int level,bool render) {
    if(x>=mw || y>=mh || e.fail)return;
    int dim=bigger(tw,th);
    bool split=false;
    if(render)split=cell(x,y).txw<tw || cell(x,y).txh<th;
    else if(!b.skip && select_tx && dim>4 && level<2) {
        int maximum=smaller(64,bigger(b.bw,b.bh));
        int ctx=(dim!=maximum)*3+(6-log2i(maximum))*6;
        if(y>ymin) {
            const auto &v=cell(x,y-1);
            ctx+=(v.copy && v.skip?v.bw:v.txw)<tw;
        }
        if(x>xmin) {
            const auto &v=cell(x-1,y);
            ctx+=(v.copy && v.skip?v.bh:v.txh)<th;
        }
        split=e(model.txfm_split[ctx]);
    }
    if(split) {
        if(dim<=4 || level>=2) {e.fail=true;return;}
        int dw=tw==dim?tw/2:tw,dh=th==dim?th/2:th;
        for(int j=y;j<y+th;j+=dh)for(int i=x;i<x+tw;i+=dw)
            copy_tree(b,i,j,dw,dh,level+1,render);
    } else if(render)residual(b,0,x,y,tw,th,b.bw,b.bh);
    else for(int j=y;j<y+th;j+=4)for(int i=x;i<x+tw;i+=4) {
        cell(i,j).txw=tw;cell(i,j).txh=th;
    }
}
}
