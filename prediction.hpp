// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "grid.hpp"
namespace {
static const int *weights(int n) {
    constexpr const int *list[]={sm_weights_tx_4x4,sm_weights_tx_8x8,sm_weights_tx_16x16,
                                 sm_weights_tx_32x32,sm_weights_tx_64x64};
    return list[log2i(n)-2];
}
static int edge_strength(int size,int d,bool smooth) {
    if(smooth) {
        if(size<=8)return (d>=40)+(d>=64);
        if(size<=16)return (d>=20)+(d>=48);
        return size<=24 && d<4?0:3;
    }
    if(size<=8)return d>=56;
    if(size<=16)return d>=40;
    if(size<=24)return (d>=8)+(d>=16)+(d>=32);
    if(size<=32)return 1+(d>=4)+(d>=32);
    return 3;
}
static void blur(int *edge,int count,int strength) {
    if(!strength)return;
    int copy[129];
    for(int k=-1;k<count;++k)copy[k+1]=edge[k];
    for(int k=0;k<count;++k) {
        int t=0;
        for(int j=0;j<5;++j)t+=copy[clamp(k+j-1,0,count)]*intra_edge_kernel[strength-1][j];
        edge[k]=rnd(t,4);
    }
}
static int sample(const int *line,int position,int zoom,int count) {
    int point=position*(1<<zoom);
    int base=point>>6, end=(count-1)<<zoom;
    if(base>=end)return line[end];
    if(base<-(1<<zoom))return line[-(1<<zoom)];
    int mix=(point>>1)&31;
    return rnd((32-mix)*line[base]+mix*line[base+1],5);
}
void Decoder::predict(Block &b,int p,int x,int y,int tw,int th) {
    Plane &a=pl[p];
    int mode=p?b.uv:b.ym, bx=(b.x>>xsub(p))&~3, by=(b.y>>ysub(p))&~3;
    if(b.colors[p]) {
        int stride=bigger(4,b.bw>>xsub(p));
        for(int i=0;i<th;++i)for(int j=0;j<tw;++j) {
            int id=b.indices[p>0][(y+i-by)*stride+x+j-bx];
            a.at(x+j,y+i)=b.palette[p][id];
        }
        return;
    }
    int topStore[260]{},sideStore[260]{};
    int *top=topStore+2,*side=sideStore+2;
    bool up=y>a.top,left=x>a.left;
    int mid=1<<(depth-1), size=tw+th;
    int wx=smaller(a.wide-x,tw*(1+a.ready(x+tw,y-1)));
    int hy=smaller(a.high-y,th*(1+a.ready(x-1,y+th)));
    for(int i=0;i<size;++i) {
        top[i]=up?a.at(x+smaller(i,wx-1),y-1):left?a.at(x-1,y):mid-1;
        side[i]=left?a.at(x-1,y+smaller(i,hy-1)):up?a.at(x,y-1):mid+1;
    }
    top[-1]=side[-1]=up && left?a.at(x-1,y-1):up?top[0]:left?side[0]:mid;
    if(!p && b.fi>=0) {
        for(int i=0;i<th;i+=2)for(int j=0;j<tw;j+=4) {
            int around[7];
            for(int k=0;k<5;++k)around[k]=!i?top[j+k-1]:!j && !k?side[i-1]:a.at(x+j+k-1,y+i-1);
            for(int k=0;k<2;++k)around[5+k]=!j?side[i+k]:a.at(x+j-1,y+i+k);
            for(int k=0;k<8;++k) {
                int value=0;
                for(int r=0;r<7;++r)value+=intra_filter_taps[b.fi][k][r]*around[r];
                a.at(x+j+k%4,y+i+k/4)=clip(rnd(value,4));
            }
        }
        return;
    }
    if(!mode || mode==13) {
        int sum=0,n=0;
        if(up)for(int j=0;j<tw;++j){sum+=top[j];++n;}
        if(left)for(int j=0;j<th;++j){sum+=side[j];++n;}
        int dc=n?(sum+n/2)/n:mid;
        int light[1024],avg=0;
        if(mode==13 && b.alpha[p]) {
            int lastx=smaller(mw,b.x+b.bw),lasty=smaller(mh,b.y+b.bh);
            for(int i=0;i<th;++i)for(int j=0;j<tw;++j) {
                int u=smaller((x+j)<<sx,lastx-(1<<sx)),v=smaller((y+i)<<sy,lasty-(1<<sy));
                int val=0;
                for(int r=0;r<=sy;++r)for(int s=0;s<=sx;++s)val+=pl[0].at(u+s,v+r);
                avg+=light[i*tw+j]=val<<(3-sx-sy);
            }
            avg=rnd(avg,log2i(tw*th));
        }
        for(int i=0;i<th;++i)for(int j=0;j<tw;++j)
            a.at(x+j,y+i)=mode==13 && b.alpha[p]?clip(dc+symround(b.alpha[p]*(light[i*tw+j]-avg),6)):dc;
        return;
    }
    if(mode>=9) {
        const int *wxv=weights(tw),*wyv=weights(th);
        for(int i=0;i<th;++i)for(int j=0;j<tw;++j) {
            int out;
            if(mode==12) {
                int c0=top[-1],da=mag(top[j]-c0),db=mag(side[i]-c0),dd=mag(top[j]+side[i]-2*c0);
                out=da<=db && da<=dd?side[i]:db<=dd?top[j]:c0;
            } else {
                int v=top[j]*wyv[i]+side[th-1]*(256-wyv[i]);
                int u=side[i]*wxv[j]+top[tw-1]*(256-wxv[j]);
                out=mode==9?rnd(v+u,9):rnd(mode==10?v:u,8);
            }
            a.at(x+j,y+i)=out;
        }
        return;
    }
    constexpr int angles[]={0,90,180,45,135,113,157,203,67};
    int angle=angles[mode]+b.angle[p>0],zu=0,zl=0;
    if(edges && angle!=90 && angle!=180) {
        auto smooth=[](int m){return m>=9 && m<=11;};
        bool type=(by>a.top && smooth(a.mark(bx,by-1).mode)) || (bx>a.left && smooth(a.mark(bx-1,by).mode));
        if(angle>90 && angle<180 && size>=24)top[-1]=side[-1]=rnd(5*side[0]+6*top[-1]+5*top[0],4);
        if(up)blur(top,smaller(tw,a.wide-x)+(angle<90?th:0),edge_strength(size,mag(angle-90),type));
        if(left)blur(side,smaller(th,a.high-y)+(angle>180?tw:0),edge_strength(size,mag(angle-180),type));
        auto expand=[&](int *line,int d,int n){
            if(d>=40 || size>(type?8:16))return 0;
            int st[20]{};
            for(int k=-2;k<=n;++k)st[k+2]=line[clamp(k,-1,n-1)];
            line[-2]=st[0];
            for(int k=0;k<n;++k) {
                line[2*k-1]=clip(rnd(9*(st[k+1]+st[k+2])-st[k]-st[k+3],4));
                line[2*k]=st[k+2];
            }
            return 1;
        };
        zu=expand(top,mag(angle-90),angle<90?size:tw);
        zl=expand(side,mag(angle-180),angle>180?size:th);
    }
    int dx=angle<90?dr_intra_derivative[angle]:angle>90 && angle<180?dr_intra_derivative[180-angle]:0;
    int dy=angle>180?dr_intra_derivative[270-angle]:angle>90 && angle<180?dr_intra_derivative[angle-90]:0;
    for(int i=0;i<th;++i)for(int j=0;j<tw;++j) {
        int u=j*64+(angle<90?1:-1)*(i+1)*dx;
        int v=i*64+(angle>180?1:-1)*(j+1)*dy;
        a.at(x+j,y+i)=angle<180 && u>=-64?sample(top,u,zu,angle<90?size:tw):sample(side,v,zl,angle>180?size:th);
    }
}
}
