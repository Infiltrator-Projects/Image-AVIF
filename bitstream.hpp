// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "prediction.hpp"
#include "tile.hpp"
namespace {
int Decoder::group(Bits &b,int &next) {
    int count=nx*ny,start=0,stop=count-1;
    if(count>1 && b.get()) {
        int width=ceil_log(nx)+ceil_log(ny);
        start=b.get(width); stop=b.get(width);
    }
    if(start!=next || stop<start || stop>=count)return BAD;
    b.align();
    for(;next<=stop;++next) {
        size_t bytes;
        if(next<stop) {
            bytes=1;
            for(int k=0;k<tile_size;++k)bytes+=size_t(b.get(8))<<(8*k);
        } else bytes=b.n-b.pos/8;
        if(b.fail || !bytes || bytes>b.n-b.pos/8)return BAD;
        int rc=tile(next%nx,next/nx,b.data+b.pos/8,bytes);
        if(rc!=OK)return rc;
        b.pos+=bytes*8;
    }
    return OK;
}
int Decoder::unpack(const u8 *src,size_t n) {
    bool seen=false,started=false;
    int next=0;
    for(size_t k=0;k<n;) {
        u8 tag=src[k++];
        if(tag&129)return BAD;
        int type=(tag>>3)&15;
        if(tag&4) {
            if(k==n)return BAD;
            if(src[k++]&0xf8)return UNAVAILABLE;
        }
        size_t len=n-k;
        if(tag&2) {
            len=0;
            for(int off=0;;off+=7) {
                if(off>=56 || k==n)return BAD;
                u8 v=src[k++];
                len|=size_t(v&127)<<off;
                if(!(v&128))break;
            }
        }
        if(len>n-k)return BAD;
        Bits b{src+k,len};k+=len;
        if(type==1) {
            if(seen)return UNAVAILABLE;
            int rc=sequence(b);if(rc!=OK)return rc;
            seen=true;
        }
        if(type==3 || type==6) {
            if(!seen || started)return BAD;
            int rc=frame(b);
            if(type==6)b.align();
            if(rc!=OK)return rc;
            rc=allocate();if(rc!=OK)return rc;
            started=true;
        }
        if(type==4 || type==6) {
            if(!started)return BAD;
            int rc=group(b,next);
            if(rc!=OK)return rc;
            if(next==nx*ny) {
                if(!lossless && !intrabc) {deblock();return enhance();}
                return OK;
            }
        }
    }
    return BAD;
}
}
