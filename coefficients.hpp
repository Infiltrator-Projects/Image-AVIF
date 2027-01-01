// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "output.hpp"

namespace avwriter {
struct Level { u8 sum; signed char sign; };

// Reversible lifting transform, applied to columns before rows.
static void lift(int *a,int stride) {
    int x=a[0]+a[stride], y=a[3*stride]-a[2*stride], m=(x-y)>>1;
    int b=m-a[2*stride], d=m-a[stride];
    a[0]=x-b; a[stride]=b; a[2*stride]=y+d; a[3*stride]=d;
}
struct Tile {
    const InfiltratrSurface &src;
    bool mono;
    int left,top,right,bottom;
    Level *marks;
    Entropy e;
    Probabilities c=initial;
    int sample(int x,int y,int p) const {
        constexpr int shifts[]={8,0,16};
        size_t col=smaller<size_t>(x,src.width-1),row=smaller<size_t>(y,src.height-1);
        return (src.pixels[row*src.width+col]>>(mono?24:shifts[p]))&255;
    }
    void residual(int x,int y,int p) {
        int count=0,sum=0;
        if(y>top) {for(int i=0;i<4;++i)sum+=sample(x+i,y-1,p);count+=4;}
        if(x>left) {for(int i=0;i<4;++i)sum+=sample(x-1,y+i,p);count+=4;}
        int pred=count?(sum+count/2)/count:128;
        int a[16];
        for(int j=0;j<16;++j)a[j]=sample(x+j%4,y+j/4,p)-pred;
        for(int j=0;j<4;++j)lift(a+j,4);
        for(int j=0;j<4;++j)lift(a+4*j,1);
        const int *scan=default_scan_4x4;
        int end=16;
        while(end && !a[scan[end-1]])--end;
        int pitch=(right-left)/4;
        Level *here=marks+((p*(bottom-top)+y-top)/4)*pitch+(x-left)/4;
        Level above=y>top?here[-pitch]:Level{},side=x>left?here[-1]:Level{};
        int u=above.sum,v=side.sum,dc=above.sign+side.sign,pt=p!=0;
        int context=p?10+(u!=0)+(v!=0):!u && !v?1:!u || !v?2+(u+v>3):4+(u>3)+(v>3);
        *here={};
        e.sym(c.txb_skip[0][0][context],!end);
        if(!end)return;
        if(end<=2)e.sym(c.eob_pt_16[0][pt][0],end-1);
        else {
            int k=log2i(end-1)-1;
            e.sym(c.eob_pt_16[0][pt][0],k+2);
            e.sym(c.eob_extra[0][0][pt][k],((end-1)>>k)&1);
            e.literal(k,end-1);
        }
        // Emit base magnitudes in reverse scan order. Their contexts use
        // only the levels already available to a decoder.
        int levels[16]{};
        for(int i=end-1;i>=0;--i) {
            int pos=scan[i],r=pos/4,s=pos%4,n=mag(a[pos]);
            auto near=[&](int dy,int dx,int cap) {
                return r+dy<4 && s+dx<4?smaller(cap,levels[pos+dy*4+dx]):0;
            };
            if(i==end-1)e.sym(c.coeff_base_eob[0][0][pt][(i>0)+(i>2)+(i>4)],smaller(n,3)-1);
            else {
                int weight=near(0,1,3)+near(1,0,3)+near(1,1,3)+near(2,0,3)+near(0,2,3);
                int offset=r+s<2?1:r+s<4?6:21;
                int idx=!pos?0:offset+smaller(4,(weight+1)/2);
                e.sym(c.coeff_base[0][0][pt][idx],smaller(n,3));
            }
            if(n>=3) {
                int weight=near(0,1,15)+near(1,0,15)+near(1,1,15);
                int idx=smaller(6,(weight+1)/2)+(!pos?0:r<2 && s<2?7:14);
                for(int offset=3;offset<=12;offset+=3) {
                    int more=smaller(3,n-offset);
                    e.sym(c.coeff_br[0][0][pt][idx],more);
                    if(more<3)break;
                }
            }
            levels[pos]=smaller(n,15);
        }
        for(int i=0;i<end;++i) {
            int value=a[scan[i]],n=mag(value);
            if(!n)continue;
            if(i)e.bit(value<0);
            else {
                e.sym(c.dc_sign[0][pt][dc<0?1:dc>0?2:0],value<0);
                here->sign=value<0?-1:1;
            }
            if(n>=15) {
                int bits=log2i(n-14);
                e.literal(bits,0); e.literal(bits+1,n-14);
            }
            here->sum=u8(smaller(63,here->sum+n));
        }
    }
    void partition(int x,int y,int width) {
        if(x>=right || y>=bottom || e.out.error)return;
        int half=width/2;
        bool hor=x+half<right,ver=y+half<bottom;
        int ctx=width==8?0:(y>top)+2*(x>left);
        u16 *d=width==8?c.partition_w8[ctx]:width==16?c.partition_w16[ctx]:
            width==32?c.partition_w32[ctx]:c.partition_w64[ctx];
        if(hor && ver)e.code(d,width==8?4:10,width==8?0:3);
        else if(hor || ver) {
            auto mass=[&](int j){return d[j]-d[j-1];};
            int sum=mass(3)+mass(4)+mass(6)+(hor?mass(2)+mass(7)+mass(9):mass(1)+mass(5)+mass(8));
            e.bit(1,32768-sum);
        }
        if(width>8) {
            for(int j=0;j<4;++j)partition(x+j%2*half,y+j/2*half,half);
            return;
        }
        e.sym(c.skip[0],0);
        e.sym(c.intra_frame_y_mode[0][0],0);
        if(!mono)e.sym(c.uv_mode_cfl_not_allowed[0],0);
        for(int p=0;p<(mono?1:3);++p)
            for(int j=0;j<4;++j)residual(x+j%2*4,y+j/2*4,p);
    }
};
}
