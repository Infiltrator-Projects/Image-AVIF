// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "grid.hpp"
namespace {
constexpr size_t probe_bytes=256,format_limit=max_input;
constexpr u32 four(const char *s) {
    return (u32(s[0])<<24)|(u32(s[1])<<16)|(u32(s[2])<<8)|u32(s[3]);
}
struct Bytes {
    const u8 *p=nullptr;
    size_t n=0;
    bool error=false;
    u64 take(int count) {
        if(unsigned(count)>8 || size_t(count)>n) {error=true;return 0;}
        u64 v=0;
        for(int i=0;i<count;++i)v=(v<<8)|*p++;
        n-=count;
        return v;
    }
    u32 box(Bytes &body) {
        body={};
        if(!n || error)return 0;
        size_t bytes=take(4),header=8;
        u32 name=take(4);
        if(bytes==1){bytes=take(8);header=16;}
        else if(bytes==0)bytes=n+8;
        if(!name || bytes<header || bytes-header>n || error){error=true;return 0;}
        body={p,bytes-header};
        p+=body.n;n-=body.n;
        return name;
    }
    Bytes find(const char *name) const {
        Bytes src=*this,body;
        while(u32 type=src.box(body))if(type==four(name))return body;
        return {};
    }
};
static bool matches(const u8 *p,size_t n) {
    Bytes f{p,n};
    size_t length=f.take(4);
    if(f.take(4)!=four("ftyp"))return false;
    if(length==1)length=f.take(8);
    if(f.error || length<size_t(f.p-p)+8)return false;
    u32 brand=f.take(4);
    if(brand==four("avif") || brand==four("avis"))return true;
    f.take(4);
    while(f.n>=4 && size_t(f.p-p)+4<=length)if(f.take(4)==four("avif"))return true;
    return false;
}
struct Item {
    u32 id=0;
    Bytes coded;
    int matrix=-1,full=0,rotation=0,mirror=-1;
    bool opacity=false;
    int locate(Bytes src,Bytes meta) {
        Bytes table=meta.find("iloc");
        unsigned ver=table.take(4)>>24;
        int a=table.take(1),b=table.take(1);
        if(ver>2)return UNAVAILABLE;
        u32 count=table.take(ver==2?4:2);
        if(count>65536)return LIMIT;
        while(count-- && !table.error) {
            u32 key=table.take(ver==2?4:2);
            int method=ver?int(table.take(2)&15):0;
            unsigned ref=table.take(2);
            size_t base=table.take(b>>4);
            int parts=table.take(2);
            if(key==id && (parts!=1 || ref || method>1))return UNAVAILABLE;
            for(int j=0;j<parts && !table.error;++j) {
                if(ver)table.take(b&15);
                size_t offset=table.take(a>>4),len=table.take(a&15);
                if(key!=id)continue;
                Bytes region=method?meta.find("idat"):src;
                if(table.error || !len || base>region.n || offset>region.n-base || len>region.n-base-offset)return BAD;
                coded={region.p+base+offset,len};
                return OK;
            }
        }
        return BAD;
    }
    int property(u32 type,Bytes prop) {
        if(type==four("colr") && prop.take(4)==four("nclx")) {
            prop.take(4);matrix=prop.take(2);full=prop.take(1)>>7;
        } else if(type==four("irot"))rotation=prop.take(1)&3;
        else if(type==four("imir"))mirror=prop.take(1)&1;
        else if(type==four("auxC")) {
            prop.take(4);
            constexpr char alpha[]="urn:mpeg:mpegB:cicp:systems:auxiliary:alpha";
            opacity=prop.n>=sizeof alpha;
            for(size_t j=0;opacity && j<sizeof alpha;++j)opacity=prop.p[j]==alpha[j];
        } else if(type==four("clap"))return UNAVAILABLE;
        return prop.error?BAD:OK;
    }
    int properties(Bytes meta) {
        Bytes group=meta.find("iprp"),list=group.find("ipco"),map=group.find("ipma");
        if(!map.n)return OK;
        u32 flags=map.take(4),count=map.take(4);
        if(count>65536)return LIMIT;
        while(count-- && !map.error) {
            u32 key=map.take((flags>>24)?4:2);
            int m=map.take(1);
            while(m-- && !map.error) {
                int pos=flags&1?int(map.take(2)&32767):int(map.take(1)&127);
                if(key!=id || !pos)continue;
                Bytes props=list,prop;
                u32 name=0;
                while(pos--)if(!(name=props.box(prop)))return BAD;
                int rc=property(name,prop);
                if(rc!=OK)return rc;
            }
            if(key==id && !map.error)return OK;
        }
        return BAD;
    }
    int type_check(Bytes meta) {
        Bytes table=meta.find("iinf"),entry;
        unsigned ver=table.take(4)>>24;
        table.take(ver?4:2);
        while(u32 type=table.box(entry))if(type==four("infe")) {
            int version=entry.take(4)>>24;
            if(version!=2 && version!=3)continue;
            if(entry.take(version==3?4:2)!=id)continue;
            if(entry.take(2))return UNAVAILABLE;
            return entry.take(4)==four("av01")?OK:UNAVAILABLE;
        }
        return BAD;
    }
};
static int read_items(Bytes src, Item &image,Item &alpha) {
    Bytes meta=src.find("meta");
    meta.take(4);
    Bytes primary=meta.find("pitm");
    unsigned version=primary.take(4)>>24;
    image.id=primary.take(version?4:2);
    if(!image.id)return BAD;
    int rc=image.type_check(meta);
    if(rc==OK)rc=image.locate(src,meta);
    if(rc==OK)rc=image.properties(meta);
    if(rc!=OK)return rc;
    Bytes refs=meta.find("iref"),link;
    if(!refs.n)return OK;
    int width=refs.take(4)>>24?4:2;
    int checked=0;
    while(u32 type=refs.box(link)) {
        if(type!=four("auxl") && type!=four("prem"))continue;
        u32 id=link.take(width);
        if(type==four("prem") && id==image.id)return UNAVAILABLE;
        int links=link.take(2);
        for(int j=0;j<links && !link.error;++j)if(link.take(width)==image.id && type==four("auxl")) {
            if(++checked>16)return LIMIT;
            Item aux;
            aux.id=id;
            rc=aux.properties(meta);if(rc!=OK)return rc;
            if(!aux.opacity)continue;
            rc=aux.type_check(meta);
            if(rc==OK)rc=aux.locate(src,meta);
            if(rc!=OK)return rc;
            alpha=aux;
        }
        if(link.error)return BAD;
    }
    return refs.error?BAD:OK;
}
}
