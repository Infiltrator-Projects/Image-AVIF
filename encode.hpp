// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "coefficients.hpp"

namespace avwriter {
static int picture(Output &o,const InfiltratrSurface &src,const InfiltratrFileSinkV1 &sink,
                   bool mono,size_t &progress,size_t total) {
    const int w=src.width,h=src.height;
    BitsOut b{o};
    size_t seq=o.obu(0x0a);
    b.bits(3,mono?0:1); b.bits(2,3); b.bits(5,31); // reduced still, unconstrained level
    b.bits(8,255); b.bits(16,w-1); b.bits(16,h-1);
    b.bits(7,0); // 64x64, no intra filters, scaling, restoration or high bit depth
    if(mono)b.bits(3,5);
    else {
        b.bits(1,1); b.bits(8,1); b.bits(8,13); b.bits(8,0); // full-range sRGB GBR
        b.bits(1,0);
    }
    b.bits(2,1); b.align();
    o.finish(seq);

    size_t frame=o.obu(0x32);
    b.bits(4,1); // adaptive coding, no screen tools, same size, uniform tiles
    int cols=divup(w,64),rows=divup(h,64);
    int nx=ceil_log(divup(cols,64)),ny=bigger(0,ceil_log(divup(cols*rows,2304))-nx);
    if(nx<smaller(6,ceil_log(cols)))b.bits(1,0);
    if(ny<smaller(6,ceil_log(rows)))b.bits(1,0);
    if(nx+ny) {b.bits(nx+ny,0); b.bits(2,3);}
    b.bits(mono?12:14,0); // lossless quantisation, no deltas, matrices or segmentation
    b.align();
    if(nx+ny)o.put(0); // one tile group covers the entire frame
    int dx=64*divup(cols,1<<nx),dy=64*divup(rows,1<<ny);
    int mw=(w+7)&~7,mh=(h+7)&~7;
    Temp storage(size_t(dx)*dy/16*(mono?1:3)*sizeof(Level));
    if(!storage.p)return NOMEM;
    for(int y=0;y<mh;y+=dy)for(int x=0;x<mw;x+=dx) {
        bool last=x+dx>=mw && y+dy>=mh;
        if(!last)o.be(0);
        size_t pos=o.used;
        Tile t{src,mono,x,y,smaller(mw,x+dx),smaller(mh,y+dy),
               static_cast<Level*>(storage.p),{o,pos}};
        for(int j=y;j<t.bottom;j+=64) {
            for(int i=x;i<t.right;i+=64)t.partition(i,j,64);
            if(o.error)return o.error;
            progress+=divup(t.right-x,64);
            if(sink.progress && sink.progress(sink.context,progress,total))return INFILTRATR_FILE_CANCELLED;
        }
        t.e.finish();
        if(!last)o.patch(pos-4,o.used-pos-1,true);
        if(o.error)return o.error;
    }
    o.finish(frame);
    return o.error;
}

static int file(Output &o,const InfiltratrSurface &src,const InfiltratrFileSinkV1 &sink,int items) {
    size_t ftyp=o.box("ftyp");
    o.text("avif");o.be(0);o.text("avifmif1miaf");o.end(ftyp);
    size_t meta=o.box("meta",true);
    size_t hdlr=o.box("hdlr",true);
    o.be(0);o.text("pict");o.be(0);o.be(0);o.be(0);o.text("Picture");o.put(0);o.end(hdlr);
    size_t primary=o.box("pitm",true);o.be(1,2);o.end(primary);
    size_t iloc=o.box("iloc",true),record[2]{};
    o.be(0x4400,2);o.be(items,2);
    for(int i=0;i<items;++i) {
        o.be(i+1,2);o.be(0,2);o.be(1,2);
        record[i]=o.used;o.be(0);o.be(0);
    }
    o.end(iloc);
    size_t info=o.box("iinf",true);o.be(items,2);
    for(int i=0;i<items;++i) {
        size_t item=o.box("infe");
        o.be(2u<<24);o.be(i+1,2);o.be(0,2);o.text("av01");
        o.text(i?"Alpha":"Colour");o.put(0);o.end(item);
    }
    o.end(info);
    if(items==2) {
        size_t refs=o.box("iref",true),link=o.box("auxl");
        o.be(2,2);o.be(1,2);o.be(1,2);o.end(link);o.end(refs);
    }
    size_t iprp=o.box("iprp"),ipco=o.box("ipco");
    size_t size=o.box("ispe",true);o.be(src.width);o.be(src.height);o.end(size);
    size_t pixels=o.box("pixi",true);o.be(0x03080808);o.end(pixels);
    size_t av1=o.box("av1C");o.be(0x813f0000);o.end(av1);
    size_t colour=o.box("colr");o.text("nclx");o.be(1,2);o.be(13,2);o.be(0,2);o.put(128);o.end(colour);
    if(items==2) {
        pixels=o.box("pixi",true);o.be(0x0108,2);o.end(pixels);
        av1=o.box("av1C");o.be(0x811f1c00);o.end(av1);
        size_t aux=o.box("auxC",true);
        o.text("urn:mpeg:mpegB:cicp:systems:auxiliary:alpha");o.put(0);o.end(aux);
    }
    o.end(ipco);
    size_t ipma=o.box("ipma",true);o.be(items);
    o.be(1,2);o.put(4);o.be(0x01028304);
    if(items==2) {o.be(2,2);o.put(4);o.be(0x01058687);}
    o.end(ipma);o.end(iprp);o.end(meta);
    size_t mdat=o.box("mdat"),progress=0;
    size_t total=items*divup(src.width,64)*divup(src.height,64);
    for(int i=0;i<items;++i) {
        size_t start=o.used;
        int rc=picture(o,src,sink,i!=0,progress,total);
        if(rc!=OK)return rc;
        o.patch(record[i],start);
        o.patch(record[i]+4,o.used-start);
    }
    o.end(mdat);
    return o.error;
}
}
static int32_t encode(const InfiltratrSurface *s,const InfiltratrFileSinkV1 *dest) {
    if(!valid(s) || !dest || !dest->write_at)return INVALID;
    if(s->width>65535 || s->height>65535)return LIMIT;
    int items=1;
    for(size_t i=0;i<s->width*s->height;++i)if(s->pixels[i]>>24!=255) {items=2;break;}
    Temp memory(format_limit);
    if(!memory.p)return NOMEM;
    avwriter::Output output{static_cast<u8*>(memory.p)};
    int rc=avwriter::file(output,*s,*dest,items);
    if(rc!=OK)return rc;
    return dest->write_at(dest->context,0,output.data,output.used);
}
