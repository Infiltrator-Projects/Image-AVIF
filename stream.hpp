// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "numbers.hpp"
#include "probabilities.hpp"

namespace {
using U16=uint16_t;
static int clamp(int x,int lo,int hi) { return x<lo?lo:x>hi?hi:x; }
static int mag(int x) { return x<0?-x:x; }
static int rnd(i64 x,int n) { return int((x+((i64(1)<<n)>>1))>>n); }
static int symround(i64 x,int n) { return x<0?-rnd(-x,n):rnd(x,n); }
static int log2i(unsigned n) { return n?31-__builtin_clz(n):0; }
static int ceil_log(unsigned n) { return n<=1?0:log2i(n-1)+1; }
static int divup(int x,int n) { return (x+n-1)/n; }
struct Bits {
    const u8 *data;
    size_t n, pos=0;
    bool fail=false;
    unsigned get(unsigned count=1) {
        if (count>32 || pos+count>8*n) { fail=true; return 0; }
        unsigned val=0;
        while (count--) {
            val=val*2+((data[pos>>3]>>(7-(pos&7)))&1);
            ++pos;
        }
        return val;
    }
    int signed_bits(int k) {
        int v=int(get(k)), top=1<<(k-1);
        return (v^top)-top;
    }
    int delta() { return get()?signed_bits(7):0; }
    int uniform(int range) {
        if (range<2) return 0;
        int k=log2i(range), m=(2<<k)-range, v=int(get(k));
        return v<m?v:2*v-m+int(get());
    }
    void align() { while (!fail && pos%8) if (get()) fail=true; }
};

// AV1's inverse cumulative range, with a 15-bit lookahead.
struct Range {
    const u8 *data=nullptr;
    size_t n=0,pos=0;
    unsigned span=32768, code=0;
    bool update=true, fail=false;
    void shift(int count) {
        while (count-->0) {
            unsigned b=pos<8*n?(data[pos/8]>>(7-pos%8))&1:0;
            ++pos;
            code=2*code+1-b;
        }
        if (pos>8*n+15) fail=true;
    }
    void start(const u8 *p,size_t bytes,bool adapt) {
        data=p; n=bytes; pos=0; span=32768; code=0;
        update=adapt; fail=!n; shift(15);
    }
    int read(U16 *dist,int count,bool adapt=true) {
        if (fail) return 0;
        unsigned high=span, low=0;
        int s=0;
        for (;s<count-1;++s) {
            low=(((span>>8)*((32768-dist[s])>>6))>>1)+4*(count-1-s);
            if (code>=low) break;
            high=low;
        }
        if (s==count-1) low=0;
        if (low>=high || code>=high || code<low) { fail=true; return 0; }
        code-=low; span=high-low;
        int bits=15-log2i(span);
        span<<=bits; shift(bits);
        if (update && adapt) {
            int rate=3+(dist[count]>=16)+(dist[count]>=32)+(count==2?1:count==3?1:2);
            for(int j=0;j<count-1;++j) {
                if (j<s) dist[j]-=dist[j]>>rate;
                else dist[j]+=(32768-dist[j])>>rate;
            }
            if(dist[count]<32) ++dist[count];
        }
        return s;
    }
    template<size_t K> int operator()(U16 (&p)[K]) {return read(p,K-1);}
    int bit(int prob=16384) {
        U16 cdf[3]={U16(prob),32768,0};
        return read(cdf,2,false);
    }
    int literal(int k) {
        int result=0;
        for(int j=0;j<k;++j) result=2*result+bit();
        return result;
    }
    int uniform(int nsyms) {
        if (nsyms<2) return 0;
        int k=log2i(nsyms), m=(2<<k)-nsyms, v=literal(k);
        return v<m?v:2*v-m+bit();
    }
};

struct Header {
    int profile=0, depth=8, planes=3, sx=1,sy=1, matrix=2, full=0, sb=64;
    int w=0,h=0,wb=0,hb=0, screen=2,integer=2,order=0,idlen=0;
    bool reduced=false, filter=false, edges=false, cdef=false, restore=false;
    bool grain=false, superres=false,separate=false;
    int mw=0,mh=0,q=0,qdelta[3][2]{},qset=0;
    int loop[4]{},sharp=0,ref_delta=0,damping=3,cdef_bits=0,strength[8][2]{};
    bool adapt=true,select_tx=false,small_set=false,screen_tools=false,intrabc=false,lossless=false;
    int tile_x[65]{},tile_y[65]{},nx=0,ny=0,tile_size=0,delta_step=0,lf_step=0;
    bool multi_lf=false;
    int qm[3]{15,15,15};
    int lr_type[3]{},lr_size[3]{};
    int xsub(int plane) const { return plane?sx:0; }
    int ysub(int plane) const { return plane?sy:0; }
    int clip(int value) const { return clamp(value,0,(1<<depth)-1); }
    int sequence(Bits &b) {
        profile=b.get(3); const bool still=b.get(); reduced=b.get();
        if(profile>2 || (reduced && !still)) return BAD;
        if (reduced) b.get(5);
        else {
            if(b.get()) return UNAVAILABLE; // timed sequences
            bool delay=b.get();
            int op_count=1+b.get(5);
            for(int i=0;i<op_count;++i) {
                b.get(12); if(b.get(5)>7) b.get();
                if(delay && b.get()) b.get(4);
            }
        }
        wb=1+b.get(4); hb=1+b.get(4);
        w=1+b.get(wb); h=1+b.get(hb);
        if(!reduced && b.get()) { idlen=3+b.get(4); idlen+=b.get(3); }
        sb=b.get()?128:64;
        filter=b.get(); edges=b.get();
        if(!reduced) {
            b.get(4);
            bool hint=b.get();
            if(hint)b.get(2);
            screen=b.get()?2:int(b.get());
            if(screen)integer=b.get()?2:int(b.get());
            if(hint) order=1+b.get(3);
        }
        superres=b.get(); cdef=b.get(); restore=b.get();
        if(b.get()) depth=profile==2 && b.get()?12:10;
        if(profile!=1 && b.get()) planes=1;
        int prim=2,transfer=2;
        if(b.get()) { prim=b.get(8); transfer=b.get(8); matrix=b.get(8); }
        if(planes==1) full=b.get();
        else {
            if(prim==1 && transfer==13 && matrix==0) { full=1; sx=sy=0; }
            else {
                full=b.get();
                if(profile==1) sx=sy=0;
                if(profile==2) {
                    sx=depth==12?int(b.get()):1;
                    sy=depth==12 && sx?int(b.get()):0;
                }
                if(sx && sy) b.get(2);
            }
            separate=b.get();
        }
        grain=b.get();
        return b.fail?BAD:OK;
    }
    int tiles(Bits &b) {
        int cols=divup(w,sb),rows=divup(h,sb),maxw=4096/sb, area=4096*2304/(sb*sb);
        int xbits=ceil_log(divup(cols,maxw)), ybits=0;
        int minbits=bigger(xbits,ceil_log(divup(cols*rows,area)));
        if(b.get()) {
            while(xbits<smaller(6,ceil_log(cols)) && b.get()) ++xbits;
            ybits=bigger(0,minbits-xbits);
            while(ybits<smaller(6,ceil_log(rows)) && b.get()) ++ybits;
            for(int i=0;i<cols;i+=divup(cols,1<<xbits)) tile_x[nx++]=i*sb;
            for(int i=0;i<rows;i+=divup(rows,1<<ybits)) tile_y[ny++]=i*sb;
        } else {
            int widest=1;
            for(int i=0;i<cols;) {
                if(nx>=64)return BAD;
                tile_x[nx++]=i*sb;
                int width=1+b.uniform(smaller(cols-i,maxw));
                widest=bigger(widest,width); i+=width;
            }
            int high=bigger(1,(cols*rows>>(minbits?minbits+1:0))/widest);
            for(int j=0;j<rows;) {
                if(ny>=64)return BAD;
                tile_y[ny++]=j*sb; j+=1+b.uniform(smaller(rows-j,high));
            }
            xbits=ceil_log(nx); ybits=ceil_log(ny);
        }
        tile_x[nx]=mw; tile_y[ny]=mh;
        if(xbits+ybits) { b.get(xbits+ybits); tile_size=b.get(2)+1; }
        return b.fail?BAD:OK;
    }
    int frame(Bits &b) {
        if(!reduced && (b.get() || b.get(2)!=0 || !b.get())) return UNAVAILABLE;
        adapt=!b.get();
        screen_tools=screen==2?bool(b.get()):bool(screen);
        if(screen_tools && integer==2) b.get();
        if(idlen) b.get(idlen);
        bool resize=!reduced && b.get();
        b.get(order);
        if(resize) { w=b.get(wb)+1; h=b.get(hb)+1; }
        if(w>65535 || h>65535 || u64(w)*h>max_pixels) return LIMIT;
        if(superres && b.get()) return UNAVAILABLE;
        mw=(w+7)&~7; mh=(h+7)&~7;
        if(b.get()) b.get(32);
        intrabc=screen_tools && b.get();
        if(!reduced && adapt)b.get();
        if(tiles(b)!=OK)return BAD;
        q=b.get(8); qset=(q>20)+(q>60)+(q>120);
        qdelta[0][0]=b.delta();
        if(planes>1) {
            bool diff=separate && b.get();
            qdelta[1][0]=b.delta(); qdelta[1][1]=b.delta();
            for(int k=0;k<2;++k) qdelta[2][k]=diff?b.delta():qdelta[1][k];
        }
        if(b.get()) {
            qm[0]=b.get(4);qm[1]=b.get(4);qm[2]=separate?int(b.get(4)):qm[1];
        }
        if(b.get()) return UNAVAILABLE; // segmentation
        if(q && b.get()) {
            delta_step=1<<b.get(2);
            if(!intrabc && b.get()) { lf_step=1<<b.get(2); multi_lf=b.get(); }
        }
        lossless=!q;
        for (auto &d:qdelta) if(d[0] || d[1])lossless=false;
        if(!lossless && !intrabc) {
            loop[0]=b.get(6); loop[1]=b.get(6);
            if(planes>1 && (loop[0]||loop[1])) { loop[2]=b.get(6); loop[3]=b.get(6); }
            sharp=b.get(3);
            if(b.get()) {
                ref_delta=1;
                if(b.get())for(int i=0;i<10;++i) if(b.get()) {
                    int v=b.signed_bits(7); if(!i)ref_delta=v;
                }
            }
            if(cdef) {
                damping=3+b.get(2); cdef_bits=b.get(2);
                for (int i=0;i<(1<<cdef_bits);++i) {
                    strength[i][0]=b.get(6); if(planes>1)strength[i][1]=b.get(6);
                }
            }
            if(restore) {
                for(int p=0;p<planes;++p)lr_type[p]=b.get(2);
                if(lr_type[0] || lr_type[1] || lr_type[2]) {
                    int bits=sb==128?1+int(b.get()):int(b.get());
                    if(sb==64 && bits)bits+=b.get();
                    lr_size[0]=64<<bits;
                    bool half=sx && sy && (lr_type[1] || lr_type[2]) && b.get();
                    lr_size[1]=lr_size[2]=lr_size[0]>>int(half);
                }
            }
        }
        select_tx=!lossless && b.get();
        small_set=b.get();
        if(grain && b.get()) return UNAVAILABLE;
        return b.fail?BAD:OK;
    }
};
}
