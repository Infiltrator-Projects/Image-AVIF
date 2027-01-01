// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "grid.hpp"
#include "quant.hpp"
namespace {
static int matrix_value(int level,int p,int w,int h,int pos) {
    int x=pos%w,y=pos/w;
    if(w==h) {
        int step=32/w,base=(step-1)/2;
        int row=bigger(x,y)*step+base,col=smaller(x,y)*step+base;
        return square_weights[level][p][row*(row+1)/2+col];
    }
    int dx=16/smaller(w,h),dy=32/bigger(w,h);
    int col=(w<h?x:y)*dx+(dx-1)/2,row=(w<h?y:x)*dy+(dy-1)/2;
    return tall_weights[level][p][row*16+col];
}
static const int *diagonal(int w,int h) {
    static constexpr const int *scans[4][4]={
        {default_scan_4x4,default_scan_4x8,default_scan_4x16,nullptr},
        {default_scan_8x4,default_scan_8x8,default_scan_8x16,default_scan_8x32},
        {default_scan_16x4,default_scan_16x8,default_scan_16x16,default_scan_16x32},
        {nullptr,default_scan_32x8,default_scan_32x16,default_scan_32x32}
    };
    return scans[log2i(w)-2][log2i(h)-2];
}
int Decoder::end_point(int n,int pt,int kind) {
    int a=kind!=0;
    switch(n) {
    case 16: return e(c.eob_pt_16[qset][pt][a]);
    case 32: return e(c.eob_pt_32[qset][pt][a]);
    case 64: return e(c.eob_pt_64[qset][pt][a]);
    case 128: return e(c.eob_pt_128[qset][pt][a]);
    case 256: return e(c.eob_pt_256[qset][pt][a]);
    case 512: return e(c.eob_pt_512[qset][pt]);
    default: return e(c.eob_pt_1024[qset][pt]);
    }
}
// Transform coefficients are coded in two directions. Read magnitudes
// backwards so that every spatial context is known, then restore signs.
void Decoder::residual(Block &b,int p,int x,int y,int tw,int th,int bw,int bh) {
    Plane &plane=pl[p];
    Mark next{0,u8(tw),u8(th),u8(p?b.uv:b.ym),0};
    int upper=0,side=0,dc=0;
    if(y>plane.top)for(int i=x;i<x+tw && i<plane.wide;i+=4) {
        Mark &m=plane.mark(i,y-1);
        upper=bigger(upper,int(m.level)); dc+=m.dc;
    }
    if(x>plane.left)for(int i=y;i<y+th && i<plane.high;i+=4) {
        Mark &m=plane.mark(x-1,i);
        side=bigger(side,int(m.level)); dc+=m.dc;
    }
    int pt=p!=0,sz=(log2i(tw)+log2i(th)-3)/2;
    int ctx=p?7+(upper!=0)+(side!=0)+3*(bw*bh>tw*th):
        bw==tw && bh==th?0:!upper && !side?1:
        !upper || !side?2+(upper+side>3):4+(upper>3)+(side>3);
    if (!b.skip && !e(c.txb_skip[qset][sz][ctx])) {
        Tx tx=DD;
        if(b.copy && !lossless && bigger(tw,th)<=32) {
            int sub=log2i(smaller(tw,th))-2;
            int set=small_set || bigger(tw,th)==32?3:sub==2?2:1;
            if(!p) {
                constexpr Tx full_set[]={II,VD,HD,VA,HA,VF,HF,DD,AD,DA,FD,DF,AA,FF,AF,FA};
                constexpr Tx mid_set[]={II,VD,HD,DD,AD,DA,FD,DF,AA,FF,AF,FA};
                tx=set==1?full_set[e(model.inter_tx_type_set1[sub])]:
                    set==2?mid_set[e(model.inter_tx_type_set2)]:e(model.inter_tx_type_set3[sub])?DD:II;
                for(int j=y;j<y+th;j+=4)for(int i=x;i<x+tw;i+=4)cell(i,j).type=tx;
            } else {
                tx=Tx(cell(bigger(b.x,x<<sx),bigger(b.y,y<<sy)).type);
                if((set==3 && tx!=II) || (set==2 && tx>=VA && tx<=HF))tx=DD;
            }
        } else if(!lossless && bigger(tw,th)<32) {
            if (p) {
                constexpr Tx uv[]={DD,AD,DA,DD,AA,AD,DA,DA,AD,AA,AD,DA,AA,DD};
                tx=uv[b.uv];
            } else if(cq) {
                constexpr int filtered[]={0,1,2,6,0};
                int mode=b.fi>=0?filtered[b.fi]:b.ym, sub=log2i(smaller(tw,th))-2;
                constexpr Tx narrow[]={II,DD,VD,HD,AA,AD,DA}, other[]={II,DD,AA,AD,DA};
                tx=(small_set || sub>=2)?other[e(c.intra_tx_type_set2[sub][mode])]:
                    narrow[e(c.intra_tx_type_set1[sub][mode])];
            }
        }
        int kind=(tx==HD || tx==HA || tx==HF)?1:(tx==VD || tx==VA || tx==VF)?2:0, aw=smaller(32,tw), ah=smaller(32,th), n=aw*ah;
        const int *scan=diagonal(aw,ah);
        if(!scan) {e.fail=true;return;}
        auto position=[&](int i){return kind==2?i:kind==1?(i%ah)*aw+i/ah:scan[i];};
        int point=1+end_point(n,pt,kind), end=point;
        if(point>=3) {
            int k=point-3;
            end=1+(2<<k)+(e(c.eob_extra[qset][sz][pt][k])<<k);
            end+=e.literal(k);
        }
        if(end>n) {e.fail=true;return;}
        u8 levels[1024]{};
        for(int i=end-1;i>=0;--i) {
            int pos=position(i),r=pos/aw,s=pos%aw;
            auto neighbor=[&](int a,int d,int cap) {
                return r+a<ah && s+d<aw?smaller(int(levels[(r+a)*aw+s+d]),cap):0;
            };
            int along=kind==1?s:r;
            int v;
            if(i==end-1) v=1+e(c.coeff_base_eob[qset][sz][pt][(i>0)+(i>n/8)+(i>n/4)]);
            else {
                int sum=neighbor(0,1,3)+neighbor(1,0,3);
                if(!kind) sum+=neighbor(1,1,3)+neighbor(2,0,3)+neighbor(0,2,3);
                else for(int k=2;k<=4;++k)sum+=kind==1?neighbor(0,k,3):neighbor(k,0,3);
                int off=kind?26+5*smaller(along,2):tw<th && r<2?11:
                    th<tw && s<2?16:r+s<2?1:r+s<4?6:21;
                int context=(!kind && !pos)?0:off+smaller(4,(sum+1)/2);
                v=e(c.coeff_base[qset][sz][pt][context]);
            }
            if(v>2) {
                int sum=neighbor(0,1,15)+neighbor(1,0,15)+
                    (kind==1?neighbor(0,2,15):kind==2?neighbor(2,0,15):neighbor(1,1,15));
                int context=smaller(6,(sum+1)/2)+(!pos?0:(kind?!along:(r<2 && s<2))?7:14);
                for(int i2=0;i2<4;++i2) {
                    int more=e(c.coeff_br[qset][smaller(3,sz)][pt][context]);
                    v+=more;
                    if(more<3)break;
                }
            }
            levels[pos]=u8(v);
        }
        int coeff[4096]{}, bound=1<<(7+depth);
        int bits=(depth-8)/2, divisor=tw*th>1024?4:tw*th>256?2:1;
        int dcq=dc_qlookup[bits][clamp(cq+qdelta[p][0],0,255)];
        int acq=ac_qlookup[bits][clamp(cq+qdelta[p][1],0,255)];
        for(int i=0;i<end;++i) {
            int pos=position(i),v=levels[pos];
            if(!v)continue;
            int sign=i?e.bit():e(c.dc_sign[qset][pt][dc<0?1:dc>0?2:0]);
            if(v==15) {
                int zeros=0;
                while(!e.bit())if(++zeros>20 || e.fail) {e.fail=true;return;}
                v=(14+(1<<zeros)+e.literal(zeros))&0xfffff;
            }
            next.level=u8(smaller(63,next.level+v));
            if(!i)next.dc=sign?-1:1;
            int mult=i?acq:dcq;
            if((tx<II || tx>=FD) && qm[p]<15 && !lossless)mult=rnd(mult*matrix_value(qm[p],pt,aw,ah,pos),5);
            int value=int((u64(v)*mult)&0xffffff)/divisor;
            coeff[(pos/aw)*tw+pos%aw]=clamp(sign?-value:value,-bound,bound-1);
        }
        Transform tr;
        tr.inverse(coeff,tw,th,tx,depth,lossless);
        for(int j=0;j<th;++j) for(int i=0;i<tw;++i) {
            u16 &a=plane.at(x+i,y+j);
            a=u16(clip(a+coeff[j*tw+i]));
        }
    }
    for(int j=y;j<y+th;j+=4)for(int i=x;i<x+tw;i+=4)plane.mark(i,j)=next;
}
}
