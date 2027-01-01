// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "bitstream.hpp"
#include "filters.hpp"
#include "boxes.hpp"

namespace {
// Keep chroma at fractional precision through range expansion and the
// colour matrix. Round just once when writing the viewer's straight ARGB.
static int chroma_sample(Plane &a,int x,int y,int xs,int ys,int w,int h) {
    int u=x>>xs,v=y>>ys;
    int u2=xs?clamp(u+(x%2?1:-1),0,(w-1)>>xs):u;
    int v2=ys?clamp(v+(y%2?1:-1),0,(h-1)>>ys):v;
    return a.at(u,v)*9+3*(a.at(u2,v)+a.at(u,v2))+a.at(u2,v2);
}
static int decode(const u8 *p,size_t n,Picture &im) {
    Item color,alpha;
    int status=read_items({p,n},color,alpha);
    if(status!=OK)return status;
    Decoder d,mask;
    status=d.unpack(color.coded.p,color.coded.n);
    if(status!=OK)return status;
    if(alpha.id) {
        status=mask.unpack(alpha.coded.p,alpha.coded.n);
        if(status!=OK)return status;
        if(mask.w!=d.w || mask.h!=d.h || mask.planes!=1)return UNAVAILABLE;
    }
    int mat=color.matrix<0 || color.matrix==2?d.matrix:color.matrix;
    int full=color.matrix<0?d.full:color.full;
    if(d.planes==1)mat=2;
    if(mat==0 && (d.sx || d.sy))return BAD;
    int cr=22970,cb=29032,gu=-5638,gv=-11700;
    switch(mat) {
    case 0:case 2:case 5:case 6:case 8:break;
    case 1:cr=25802;cb=30402;gu=-3069;gv=-7670;break;
    case 9:cr=24160;cb=30825;gu=-2696;gv=-9361;break;
    default:return UNAVAILABLE;
    }
    int rot=color.rotation,wd=d.w,ht=d.h;
    status=im.allocate(rot&1?ht:wd,rot&1?wd:ht);
    if(status!=OK)return status;
    im.depth=d.depth;im.alpha=alpha.id!=0;
    int scale=1<<(d.depth-8),max=(1<<d.depth)-1;
    int yr=full?max:219*scale,uvr=full?max:224*scale;
    auto quant=[](int value){return clamp(rnd(value,10),0,255);};
    for(int y=0;y<ht;++y)for(int x=0;x<wd;++x) {
        int luma=(d.pl[0].at(x,y)-(full?0:16*scale))*255*1024/yr;
        int r=luma,g=luma,b=luma;
        if(d.planes>1) {
            int u=chroma_sample(d.pl[1],x,y,d.sx,d.sy,wd,ht);
            int v=chroma_sample(d.pl[2],x,y,d.sx,d.sy,wd,ht);
            if(!mat) {
                r=(v/16-(full?0:16*scale))*255*1024/yr;
                b=(u/16-(full?0:16*scale))*255*1024/yr;
            } else {
                u=(u-128*scale*16)*255*64/uvr;
                v=(v-128*scale*16)*255*64/uvr;
                if(mat==8) {r+=v-u;g+=u;b-=u+v;}
                else {
                    r+=rnd(i64(v)*cr,14);g+=rnd(i64(u)*gu+i64(v)*gv,14);b+=rnd(i64(u)*cb,14);
                }
            }
        }
        int a=255;
        if(alpha.id) {
            int range=(1<<mask.depth)-1;
            a=(mask.pl[0].at(x,y)*255+range/2)/range;
        }
        int xx=rot==0?x:rot==1?y:rot==2?wd-1-x:ht-1-y;
        int yy=rot==0?y:rot==1?wd-1-x:rot==2?ht-1-y:x;
        if(color.mirror==0)xx=int(im.w)-1-xx;
        if(color.mirror==1)yy=int(im.h)-1-yy;
        im.pixels[yy*im.w+xx]=argb(a,quant(r),quant(g),quant(b));
    }
    return OK;
}
}
