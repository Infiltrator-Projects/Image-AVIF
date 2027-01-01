// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "grid.hpp"
namespace {
static void sort_colors(u16 *a,int n) {
    for(int i=1;i<n;++i) {
        int j=i; u16 v=a[i];
        while(j && a[j-1]>v) {a[j]=a[j-1];--j;}
        a[j]=v;
    }
}
int Decoder::palette(Block &b,bool chroma) {
    int x=b.x,y=b.y,ctx=log2i(b.bw)+log2i(b.bh)-6;
    Cell above=y>ymin?cell(x,y-1):Cell{}, left=x>xmin?cell(x-1,y):Cell{};
    for(int p=0;p<=int(chroma);++p) {
        if(p?b.uv:b.ym)continue;
        if(p?!e(c.palette_uv_mode[b.colors[0]>0]):!e(c.palette_y_mode[ctx][(above.py>0)+(left.py>0)]))continue;
        int n=2+(p?e(c.palette_uv_size[ctx]):e(c.palette_y_size[ctx]));
        b.colors[p]=n;
        int nt=y%64?(p?above.pu:above.py):0, nl=p?left.pu:left.py;
        u16 cache[16], *pal=b.palette[p];
        for(int j=0;j<nt;++j)cache[j]=above_pal[p][(x/4)%32][j];
        for(int j=0;j<nl;++j)cache[nt+j]=left_pal[p][(y/4)%32][j];
        sort_colors(cache,nt+nl);
        int used=0;
        for(int i=0;i<nt+nl && used<n;++i)if((!i || cache[i]!=cache[i-1]) && e.bit())pal[used++]=cache[i];
        if(used<n)pal[used++]=e.literal(depth);
        if(used<n) {
            int bits=depth-3+e.literal(2);
            for(int i=used;i<n;++i) {
                pal[i]=clip(pal[i-1]+e.literal(bits)+1-p);
                bits=smaller(bits,ceil_log((1<<depth)-pal[i]-1+p));
            }
        }
        sort_colors(pal,n);
        for(int i=0;i<n;++i) {
            for(int j=x;j<x+b.bw;j+=4)above_pal[p][(j/4)%32][i]=pal[i];
            for(int j=y;j<y+b.bh;j+=4)left_pal[p][(j/4)%32][i]=pal[i];
        }
        if(p) {
            b.colors[2]=n;
            u16 *v=b.palette[2];
            if(e.bit()) {
                int bits=depth-4+e.literal(2);
                v[0]=e.literal(depth);
                for(int i=1;i<n;++i) {
                    int d=e.literal(bits);
                    if(d && e.bit())d=-d;
                    v[i]=(v[i-1]+d)&((1<<depth)-1);
                }
            } else for(int i=0;i<n;++i)v[i]=e.literal(depth);
        }
    }
    return e.fail?BAD:OK;
}
void Decoder::tokens(Block &b,int p,int bw,int bh) {
    int n=b.colors[p],cols=smaller(bw,(mw-b.x)>>xsub(p)),rows=smaller(bh,(mh-b.y)>>ysub(p));
    u8 *out=b.indices[p];
    if(cols<1 || rows<1){e.fail=true;return;}
    out[0]=e.uniform(n);
    for(int d=1;d<cols+rows-1;++d)for(int j=smaller(cols-1,d);j>=bigger(0,d-rows+1);--j) {
        int i=d-j, k=i*bw+j;
        int points[8]{},permutation[8]={0,1,2,3,4,5,6,7};
        if(i)points[out[k-bw]]+=2;
        if(j)points[out[k-1]]+=2;
        if(i && j)points[out[k-bw-1]]++;
        for(int a=1;a<n;++a) {
            int m=a;
            while(m && points[permutation[m-1]]<points[a]) {permutation[m]=permutation[m-1];--m;}
            permutation[m]=a;
        }
        int hash=points[permutation[0]]+2*(points[permutation[1]]+points[permutation[2]]);
        int context=hash==2?0:9-hash;
        if(context<0 || context>4) {e.fail=true;return;}
        int symbol;
        switch(n) {
        case 2: symbol=p?e(c.palette_size_2_uv_color[context]):e(c.palette_size_2_y_color[context]);break;
        case 3: symbol=p?e(c.palette_size_3_uv_color[context]):e(c.palette_size_3_y_color[context]);break;
        case 4: symbol=p?e(c.palette_size_4_uv_color[context]):e(c.palette_size_4_y_color[context]);break;
        case 5: symbol=p?e(c.palette_size_5_uv_color[context]):e(c.palette_size_5_y_color[context]);break;
        case 6: symbol=p?e(c.palette_size_6_uv_color[context]):e(c.palette_size_6_y_color[context]);break;
        case 7: symbol=p?e(c.palette_size_7_uv_color[context]):e(c.palette_size_7_y_color[context]);break;
        case 8: symbol=p?e(c.palette_size_8_uv_color[context]):e(c.palette_size_8_y_color[context]);break;
        default:e.fail=true;return;
        }
        out[k]=u8(permutation[symbol]);
    }
    for(int i=0;i<bh;++i)for(int j=0;j<bw;++j)
        if(i>=rows || j>=cols)out[i*bw+j]=out[smaller(rows-1,i)*bw+smaller(cols-1,j)];
}
}
