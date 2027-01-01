// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

namespace avwriter {
// Keep the item offsets and lengths private until both bitstreams are complete.
// The caller only needs a sequential sink.
struct Output {
    u8 *data;
    size_t used=0;
    int error=OK;
    void put(u8 value) {
        if(used<format_limit)data[used++]=value;
        else error=LIMIT;
    }
    void be(u32 value,int bytes=4) {
        while(bytes)put(u8(value>>(8*--bytes)));
    }
    void text(const char *s) { while(*s)put(*s++); }
    size_t box(const char *name,bool full=false) {
        size_t pos=used;
        be(0); text(name);
        if(full)be(0);
        return pos;
    }
    void patch(size_t pos,u32 value,bool little=false) {
        if(error || pos+4>used) {error=LIMIT;return;}
        for(int i=0;i<4;++i)data[pos+i]=u8(value>>(8*(little?i:3-i)));
    }
    void end(size_t pos) {patch(pos,used-pos);}
    // OBU length fields permit fixed-width LEB128 up to eight bytes.
    size_t obu(u8 tag) {
        put(tag); be(0);
        return used;
    }
    void finish(size_t start) {
        if(error)return;
        size_t size=used-start;
        for(int j=0;j<4;++j) {
            data[start-4+j]=u8((size&127)|(j<3?128:0)); size>>=7;
        }
    }
};
struct BitsOut {
    Output &out;
    unsigned pending=0,byte=0;
    void bits(unsigned n,unsigned value) {
        while(n) {
            byte=byte*2+((value>>--n)&1);
            if(++pending==8) {out.put(u8(byte));byte=pending=0;}
        }
    }
    void align() {if(pending)bits(8-pending,0);}
};

// Track the lower edge of the coding interval in the non-complemented
// coordinate system. Normalisation emits whole bytes with carry propagation.
struct Entropy {
    Output &out;
    size_t start;
    unsigned span=32768,shift=0;
    u64 low=0;
    void carry() {
        for(size_t i=out.used;i>start;)if(++out.data[--i])return;
        out.error=LIMIT;
    }
    void code(u16 *d,int count,int s,bool adapt=true) {
        auto boundary=[&](int i) {
            return (((span>>8)*((32768-d[i])>>6))>>1)+4*(count-1-i);
        };
        unsigned top=s?boundary(s-1):span, bottom=s+1<count?boundary(s):0;
        low+=span-top;
        span=top-bottom;
        int n=15-log2i(span);
        low<<=n; span<<=n; shift+=n;
        while(shift>=8) {
            shift-=8;
            unsigned v=unsigned(low>>(15+shift));
            while(v>=256) {carry();v-=256;}
            out.put(u8(v));
            low&=(u64(1)<<(15+shift))-1;
        }
        if(!adapt)return;
        int rate=4+(d[count]>=16)+(d[count]>=32)+(count>=4);
        for(int j=0;j<count-1;++j) {
            if(j<s)d[j]-=d[j]>>rate;
            else d[j]+=(32768-d[j])>>rate;
        }
        if(d[count]<32)++d[count];
    }
    template<size_t K> void sym(u16 (&d)[K],int s) {code(d,K-1,s);}
    void bit(int v,int prob=16384) {
        u16 d[]={u16(prob),32768,0};
        code(d,2,v,false);
    }
    void literal(int n,int v) {while(n)bit((v>>--n)&1);}
    void finish() {
        // Pick a point with a trailing one followed by zero padding.
        unsigned v=unsigned((low+16383)>>15);
        while(v>=(1u<<shift)) {carry();v-=1u<<shift;}
        out.put(u8(((v<<1)|1)<<(7-shift)));
    }
};
}
