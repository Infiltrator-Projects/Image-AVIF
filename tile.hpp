// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "palette.hpp"
#include "copy.hpp"
namespace {
static int shape_id(int bw,int bh) {
    int a=log2i(bw)-2,d=log2i(bh)-2;
    if(a==d)return a*3;
    if(mag(a-d)==1)return smaller(a,d)*3+1+(a>d);
    if(mag(a-d)==2 && bigger(a,d)<=4)return 16+2*smaller(a,d)+(a>d);
    return -1;
}
int Decoder::block(int x,int y,int bw,int bh) {
    if(x>=xmax || y>=ymax)return OK;
    if(e.fail)return BAD;
    int id=shape_id(bw,bh);
    if(id<0)return BAD;
    Block b{x,y,bw,bh,0,0,{},{},-1,false,{},{},{}};
    bool chroma=planes>1 && (!sx || bw>4 || (x&4)) && (!sy || bh>4 || (y&4));
    int cbw=bigger(4,bw>>sx),cbh=bigger(4,bh>>sy);
    if(chroma && shape_id(cbw,cbh)<0)return BAD;
    const Cell a=y>ymin?cell(x,y-1):Cell{},l=x>xmin?cell(x-1,y):Cell{};
    b.skip=e(c.skip[a.skip+l.skip]);
    if(!b.skip && !lossless && cdef && !intrabc && !index(x,y)) {
        int v=1+e.literal(cdef_bits);
        for(int j=0;j<bh;j+=64)for(int i=0;i<bw;i+=64)index(x+i,y+j)=u8(v);
    }
    if(first && delta_step && !(b.skip && bw==sb && bh==sb)) {
        auto step=[&](u16 (&dist)[5]) {
            int v=e(dist);
            if(v==3) {int bits=e.literal(3)+1;v=1+(1<<bits)+e.literal(bits);}
            return v && e.bit()?-v:v;
        };
        cq=clamp(cq+step(c.delta_q)*delta_step,1,255);
        if(lf_step)for(int i=0;i<(multi_lf?planes+1:1);++i)
            delta[i]=clamp(delta[i]+step(multi_lf?lf_prob[i]:c.delta_lf)*lf_step,-63,63);
    }
    first=false;
    b.copy=intrabc && e(c.intrabc);
    if(b.copy) {
        int rc=vector_for(b);
        if(rc!=OK)return rc;
    } else {
        constexpr int mode_context[]={0,1,2,3,4,4,4,4,3,0,1,2,0};
        auto angle=[&](int mode) {return id>=3 && mode>=1 && mode<=8?3*(e(c.angle_delta[mode-1])-3):0;};
        b.ym=e(c.intra_frame_y_mode[mode_context[a.ym]][mode_context[l.ym]]);
        b.angle[0]=angle(b.ym);
        if(chroma) {
            bool allow=lossless?cbw==4 && cbh==4:bigger(bw,bh)<=32;
            b.uv=allow?e(c.uv_mode_cfl_allowed[b.ym]):e(c.uv_mode_cfl_not_allowed[b.ym]);
            if(b.uv==13) {
                int signs=e(c.cfl_sign)+1,u=signs/3,v=signs%3;
                if(u)b.alpha[1]=(2*u-3)*(1+e(c.cfl_alpha[3*(u-1)+v]));
                if(v)b.alpha[2]=(2*v-3)*(1+e(c.cfl_alpha[3*(v-1)+u]));
            }
            b.angle[1]=angle(b.uv);
        }
        if(screen_tools && id>=3 && bigger(bw,bh)<=64 && palette(b,chroma)!=OK)return BAD;
        if(filter && !b.ym && !b.colors[0] && bigger(bw,bh)<=32 && e(c.filter_intra[id]))b.fi=e(c.filter_intra_mode);
        if(b.colors[0])tokens(b,0,bw,bh);
        if(b.colors[1])tokens(b,1,cbw,cbh);
    }
    int tw=lossless?4:smaller(64,bw),th=lossless?4:smaller(64,bh),maxdim=bigger(tw,th);
    if(!b.copy && select_tx && maxdim>4) {
        int ctx=(y>ymin && (a.copy?a.bw:a.txw)>=tw)+(x>xmin && (l.copy?l.bh:l.txh)>=th);
        int splits=maxdim==8?e(c.tx_8x8[ctx]):maxdim==16?e(c.tx_16x16[ctx]):
            maxdim==32?e(c.tx_32x32[ctx]):e(c.tx_64x64[ctx]);
        while(splits--) {
            int d=bigger(tw,th);
            if(tw==d)tw/=2;
            if(th==d)th/=2;
        }
    }
    if(e.fail || tw<4 || th<4)return BAD;
    Cell rec{u8(bw),u8(bh),u8(b.ym),u8(b.skip),u8(b.colors[0]),u8(b.colors[1]),{},u8(tw),u8(th),0,u8(b.copy),b.dx,b.dy};
    for(int i=0;i<4;++i)rec.lf[i]=delta[multi_lf?i:0];
    for(int j=y;j<y+bh;j+=4)for(int i=x;i<x+bw;i+=4)cell(i,j)=rec;
    if(b.copy) {
        for(int j=y;j<y+bh;j+=th)for(int i=x;i<x+bw;i+=tw)copy_tree(b,i,j,tw,th,0,false);
        for(int p=0;p<(chroma?3:1);++p)if(copy_samples(b,p)!=OK)return BAD;
    }
    for(int row=0;row<bh;row+=64)for(int col=0;col<bw;col+=64)
    for(int p=0;p<(chroma?3:1);++p) {
        int pw=p?cbw:bw,ph=p?cbh:bh;
        int tx=p?(lossless?4:smaller(32,pw)):tw,ty=p?(lossless?4:smaller(32,ph)):th;
        int x0=((x+col)>>xsub(p))&~3,y0=((y+row)>>ysub(p))&~3;
        int cols=smaller(pw,64>>xsub(p)),rows=smaller(ph,64>>ysub(p));
        for(int j=y0;j<y0+rows && j<pl[p].high;j+=ty)
        for(int i=x0;i<x0+cols && i<pl[p].wide;i+=tx) {
            if(b.copy && !p)copy_tree(b,i,j,tx,ty,0,true);
            else {
                if(!b.copy)predict(b,p,i,j,tx,ty);
                residual(b,p,i,j,tx,ty,pw,ph);
            }
            if(e.fail)return BAD;
        }
    }
    return OK;
}
int Decoder::partition(int x,int y,int k) {
    if(x>=xmax || y>=ymax)return OK;
    if(k==4)return block(x,y,k,k);
    int half=k/2;
    bool right=x+half<xmax,lower=y+half<ymax;
    int ctx=(y>ymin && cell(x,y-1).bw<k)+2*(x>xmin && cell(x-1,y).bh<k);
    u16 *dist=k==8?c.partition_w8[ctx]:k==16?c.partition_w16[ctx]:k==32?c.partition_w32[ctx]:
        k==64?c.partition_w64[ctx]:c.partition_w128[ctx];
    int part=3;
    if(right && lower)part=e.read(dist,k==8?4:k==128?8:10);
    else if(right || lower) {
        if(k==8)return BAD;
        auto mass=[&](int i){return dist[i]-dist[i-1];};
        int sum=mass(3)+mass(4)+mass(6)+(right?mass(2)+mass(7):mass(1)+mass(5));
        if(k<128)sum+=mass(right?9:8);
        if(!e.bit(32768-sum))part=right?1:2;
    }
    if(e.fail)return BAD;
    if(!part)return block(x,y,k,k);
    if(part==3) {
        for(int j=0;j<4;++j) {
            int rc=partition(x+(j%2)*half,y+(j/2)*half,half);
            if(rc!=OK)return rc;
        }
        return OK;
    }
    bool vertical=part==2 || part==6 || part==7 || part==9;
    int count=part>=8?4:2,step=k/count;
    for(int i=0;i<count;++i) {
        int pieces=part>=4 && part<8 && (part&1)==i?2:1,length=k/pieces;
        for(int j=0;j<pieces;++j) {
            int rc=vertical?block(x+i*step,y+j*length,step,length):block(x+j*length,y+i*step,length,step);
            if(rc!=OK)return rc;
        }
    }
    return OK;
}
int Decoder::tile(int col,int row,const u8 *data,size_t bytes) {
    xmin=tile_x[col]; xmax=tile_x[col+1]; ymin=tile_y[row]; ymax=tile_y[row+1];
    for(int p=0;p<planes;++p) {pl[p].left=xmin>>xsub(p);pl[p].top=ymin>>ysub(p);}
    c=initial; cq=q;model=CopyModel{};
    for(auto &plane:lr)plane.last={0,0,{{3,-7,15},{3,-7,15}},{-32,31}};
    for(int i=0;i<4;++i) {
        delta[i]=0;
        for(int j=0;j<5;++j)lf_prob[i][j]=c.delta_lf[j];
    }
    e.start(data,bytes,adapt);
    for(int y=ymin;y<ymax;y+=sb)for(int x=xmin;x<xmax;x+=sb) {
        read_units(x,y);
        first=true;
        int rc=partition(x,y,sb);
        if(rc!=OK)return rc;
    }
    if(e.pos<15 || e.pos-15>=bytes*8)return BAD;
    size_t end=e.pos-15;
    u8 marker=u8(128>>(end%8));
    if((data[end/8] & (2*marker-1))!=marker)return BAD;
    for(size_t j=end/8+1;j<bytes;++j)if(data[j])return BAD;
    return e.fail?BAD:OK;
}
}
