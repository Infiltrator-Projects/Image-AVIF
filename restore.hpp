// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "grid.hpp"
namespace {
constexpr int epsilon[2][16]={
    {12,15,18,21,24,29,36,45,56,68,0,0,0,0,30,75},
    {4,6,8,9,10,11,12,13,14,15,5,8,11,14,0,0}
};
static int relative(Range &e,int low,int n,int k,int prev) {
    int val=0;
    for(int i=0;;++i) {
        int bits=k+bigger(i-1,0),span=1<<bits;
        if(n-val<=3*span) {val+=e.uniform(n-val);break;}
        if(!e.bit()) {val+=e.literal(bits);break;}
        val+=span;
    }
    int origin=prev-low;
    bool reflect=2*origin>n;
    if(reflect)origin=n-1-origin;
    int offset=val>2*origin?val:origin+(val%2?-(val+1)/2:val/2);
    return low+(reflect?n-1-offset:offset);
}
void Decoder::read_units(int x,int y) {
    for(int p=0;p<planes;++p) {
        if(!lr_type[p])continue;
        Restoration &map=lr[p];
        int dx=lr_size[p]<<xsub(p),dy=lr_size[p]<<ysub(p);
        int xmax_unit=smaller(map.cols,divup(x+sb,dx)),ymax_unit=smaller(map.rows,divup(y+sb,dy));
        for(int row=divup(y,dy);row<ymax_unit;++row)for(int col=divup(x,dx);col<xmax_unit;++col) {
            auto &u=map.units[row*map.cols+col], &last=map.last;
            u.method=lr_type[p]==2?e(c.use_wiener):lr_type[p]==3?2*e(c.use_sgrproj):e(c.restoration_type);
            if(u.method==1) {
                constexpr int low[]={-5,-23,-17};
                for(int t=0;t<2;++t)for(int k=p?1:0;k<3;++k)
                    u.coeff[t][k]=last.coeff[t][k]=relative(e,low[k],16<<k,k+1,last.coeff[t][k]);
            } else if(u.method==2) {
                u.set=e.literal(4);
                for(int t=0;t<2;++t) {
                    int v=epsilon[t][u.set]?relative(e,t?-32:-96,128,4,last.mix[t]):t?clamp(128-last.mix[0],-32,95):0;
                    u.mix[t]=last.mix[t]=v;
                }
            }
        }
    }
}
// Stripe boundary samples must come from the deblocked picture, while
// samples within each stripe come from the directionally enhanced copy.
struct Stripe {
    Plane &plane;
    const u16 *src;
    int width,height,begin,end,depth;
    int at(int x,int y) const {
        x=clamp(x,0,width-1);y=clamp(y,0,height-1);
        if(y<begin || y>=end)return plane.at(x,clamp(y,begin-2,end+1));
        return src[y*plane.pitch+x];
    }
    void filter(const Restoration::Unit &u,int x,int y,int w,int h,u16 *out) {
        int taps[2][7]{};
        for(int i=0;i<2;++i) {
            taps[i][3]=128;
            for(int k=0;k<3;++k) {
                taps[i][k]=taps[i][6-k]=u.coeff[i][k];
                taps[i][3]-=2*taps[i][k];
            }
        }
        int rows[22][16];
        int shift=depth==12?5:3,off=1<<(depth+6-shift);
        for(int i=0;i<h+6;++i)for(int j=0;j<w;++j) {
            int sum=0;
            for(int k=0;k<7;++k)sum+=taps[1][k]*at(x+j+k-3,y+i-3);
            rows[i][j]=clamp(rnd(sum,shift),-off,3*off-1);
        }
        for(int i=0;i<h;++i)for(int j=0;j<w;++j) {
            int sum=0;
            for(int k=0;k<7;++k)sum+=taps[0][k]*rows[i+k][j];
            out[i*plane.pitch+j]=clamp(rnd(sum,14-shift),0,(1<<depth)-1);
        }
    }
    void guided(const Restoration::Unit &u,int x,int y,int w,int h,u16 *out) {
        int mix[2]={u.mix[0],128-u.mix[0]-u.mix[1]};
        int total[16][16]{};
        for(int t=0;t<2;++t) {
            int eps=epsilon[t][u.set];
            if(!eps || !mix[t])continue;
            int radius=2-t,side=radius*2+1,n=side*side;
            int div=n*n*eps,scale=((1<<20)+div/2)/div;
            int a[18][18],b[18][18];
            for(int i=0;i<h+2;++i)for(int j=0;j<w+2;++j) {
                int sum=0,sq=0;
                for(int r=-radius;r<=radius;++r)for(int s=-radius;s<=radius;++s) {
                    int v=at(x+j-1+s,y+i-1+r);sum+=v;sq+=v*v;
                }
                int d=rnd(sum,depth-8);
                int diff=bigger(0,n*rnd(sq,2*(depth-8))-d*d);
                int z=rnd(i64(diff)*scale,20);
                int g=z>=255?256:!z?1:(256*z+z/2)/(z+1);
                a[i][j]=g;
                b[i][j]=rnd(i64(256-g)*sum*((4096+n/2)/n),12);
            }
            for(int i=0;i<h;++i)for(int j=0;j<w;++j) {
                int v=at(x+j,y+i),sum=0;
                for(int r=0;r<3;++r)for(int s=0;s<3;++s) {
                    int weight=t?3+(s==1 || r==1):((i+r)&1)?0:5+(s==1);
                    sum+=weight*(a[i+r][j+s]*v+b[i+r][j+s]);
                }
                total[i][j]+=mix[t]*(rnd(sum,!t && (i&1)?8:9)-v*16);
            }
        }
        for(int i=0;i<h;++i)for(int j=0;j<w;++j)
            out[i*plane.pitch+j]=clamp(at(x+j,y+i)+rnd(total[i][j],11),0,(1<<depth)-1);
    }
};
int Decoder::restore_plane(int p,const u16 *filtered) {
    Plane &a=pl[p];
    Restoration &map=lr[p];
    int xs=xsub(p),ys=ysub(p),width=divup(w,1<<xs),height=divup(h,1<<ys),unit=lr_size[p];
    Temp dst(size_t(a.pitch)*a.rows*2);
    if(!dst.p)return NOMEM;
    auto *out=static_cast<u16*>(dst.p);
    for(int y=0;y<height;) {
        int stripe=(y+(8>>ys))/(64>>ys);
        int begin=(stripe*64-8)>>ys,end=begin+(64>>ys);
        Stripe reader{a,filtered,width,height,begin,end,depth};
        int rows=smaller(16,smaller(height,end)-y);
        int row=smaller(map.rows-1,(y+(8>>ys))/unit);
        for(int x=0;x<width;x+=16) {
            int cols=smaller(16,width-x),offset=y*a.pitch+x;
            auto &u=map.units[row*map.cols+smaller(map.cols-1,x/unit)];
            if(u.method==1)reader.filter(u,x,y,cols,rows,out+offset);
            else if(u.method==2)reader.guided(u,x,y,cols,rows,out+offset);
            else for(int i=0;i<rows;++i)for(int j=0;j<cols;++j)
                out[offset+i*a.pitch+j]=filtered[offset+i*a.pitch+j];
        }
        y+=rows;
    }
    release(a.samples,dst.size);
    a.samples=out;dst.p=nullptr;
    return OK;
}
}
