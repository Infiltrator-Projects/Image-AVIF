// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "stream.hpp"
#include "copy_model.hpp"
#include "transform.hpp"

namespace {
struct Mark {
    u8 level,tw,th,mode;
    signed char dc;
};
struct Plane {
    int pitch=0, rows=0, wide=0, high=0, left=0, top=0;
    u16 *samples=nullptr;
    Mark *marks=nullptr;
    bool init(int width,int height,int xs,int ys) {
        wide=width>>xs; high=height>>ys;
        pitch=(wide+63)&~63; rows=(high+63)&~63;
        size_t count=size_t(pitch)*rows;
        samples=static_cast<u16*>(pages(count*2));
        marks=static_cast<Mark*>(pages(count/16*sizeof(Mark)));
        return samples && marks;
    }
    ~Plane() {
        size_t count=size_t(pitch)*rows;
        release(samples,count*2);
        release(marks,count/16*sizeof(Mark));
    }
    u16 &at(int x,int y) { return samples[y*pitch+x]; }
    Mark &mark(int x,int y) { return marks[(y>>2)*(pitch>>2)+(x>>2)]; }
    bool ready(int x,int y) {
        return x>=left && y>=top && x<wide && y<high && mark(x,y).tw;
    }
};
struct Cell { u8 bw,bh,ym,skip,py,pu; signed char lf[4]; u8 txw,txh,type,copy; int dx,dy; };
struct Block {
    int x,y,bw,bh;
    int ym=0,uv=0,angle[2]{},alpha[3]{},fi=-1;
    bool skip=false;
    int colors[3]{};
    u16 palette[3][8]{};
    u8 indices[2][4096];
    bool copy=false;
    int dx=0,dy=0;
};
struct Restoration {
    struct Unit {
        int method,set;
        int coeff[2][3],mix[2];
    };
    int cols=0,rows=0;
    Unit *units=nullptr;
    Unit last{};
    bool init(int w,int h,int unit) {
        cols=bigger(1,(w+unit/2)/unit);rows=bigger(1,(h+unit/2)/unit);
        units=static_cast<Unit*>(pages(size_t(cols)*rows*sizeof(Unit)));
        return units;
    }
    ~Restoration() {release(units,size_t(cols)*rows*sizeof(Unit));}
};
struct Decoder : Header {
    Restoration lr[3];
    void read_units(int x,int y);
    int restore_plane(int p,const u16 *filtered);
    CopyModel model;
    int vector_for(Block &b);
    int copy_samples(Block &b,int p);
    void copy_tree(Block &b,int x,int y,int tw,int th,int level,bool render);
    Range e;
    Probabilities c;
    Plane pl[3];
    Cell *grid=nullptr;
    u8 *indices=nullptr;
    int xmin=0,ymin=0,xmax=0,ymax=0,cq=0,gw=0,gh=0;
    int delta[4]{};
    u16 above_pal[2][32][8]{},left_pal[2][32][8]{},lf_prob[4][5]{};
    void tokens(Block &b,int p,int bw,int bh);
    bool first=false;
    ~Decoder() {
        release(grid,size_t(gw)*gh*sizeof(Cell));
        release(indices,size_t(gw/16)*(gh/16));
    }
    int allocate() {
        gw=divup(mw,sb)*(sb/4); gh=divup(mh,sb)*(sb/4);
        if(size_t(gw)*gh>max_pixels/8)return LIMIT;
        grid=static_cast<Cell*>(pages(size_t(gw)*gh*sizeof(Cell)));
        indices=static_cast<u8*>(pages(size_t(gw/16)*(gh/16)));
        if(!grid || !indices)return NOMEM;
        for(int p=0;p<planes;++p)if(!pl[p].init(mw,mh,xsub(p),ysub(p)))return NOMEM;
        for(int p=0;p<planes;++p)if(lr_type[p] &&
            !lr[p].init(divup(w,1<<xsub(p)),divup(h,1<<ysub(p)),lr_size[p]))return NOMEM;
        return OK;
    }
    Cell &cell(int x,int y) {return grid[(y>>2)*gw+(x>>2)];}
    u8 &index(int x,int y) {return indices[(y>>6)*(gw>>4)+(x>>6)];}
    int end_point(int n,int pt,int kind);
    void residual(Block &b,int p,int x,int y,int tw,int th,int bw,int bh);
    void predict(Block &b,int p,int x,int y,int tw,int th);
    int palette(Block &b,bool chroma);
    int block(int x,int y,int bw,int bh);
    int partition(int x,int y,int k);
    int tile(int col,int row,const u8 *data,size_t bytes);
    int group(Bits &b,int &next);
    int unpack(const u8 *src,size_t n);
    void deblock();
    int enhance();
};
}
