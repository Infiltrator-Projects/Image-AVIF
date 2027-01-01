// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
namespace {
enum Kernel { DCT, ADST, IDENTITY };
enum Tx { DD, AD, DA, AA, II, VD, HD, VA, HA, VF, HF, FD, DF, FF, AF, FA };
static int reverse(int i,int n) {
    int v=0;
    for(;n>1;n/=2,i/=2) v=v*2+(i&1);
    return v;
}
// Use the same clamped sum and fixed-point rotation on the odd half of
// each successive DCT and on the decreasing ADST subgroups.
struct Transform {
    int t[64],limit;
    void pair(int a,int b,bool flip=false) {
        if (flip) { int k=a; a=b; b=k; }
        int x=t[a], y=t[b];
        t[a]=clamp(x+y,-limit,limit-1);
        t[b]=clamp(x-y,-limit,limit-1);
    }
    void rotate(int i,int j,int phase,bool flip=true) {
        int c=phase>64?-cos128_lookup[128-phase]:cos128_lookup[phase];
        int s=cos128_lookup[mag(64-phase)];
        int a=t[i], b=t[j];
        t[flip?j:i]=rnd(i64(a)*c-i64(b)*s,12);
        t[flip?i:j]=rnd(i64(a)*s+i64(b)*c,12);
    }
    void cosine(const int *v,int n) {
        for(int i=0;i<n;++i)t[i]=v[reverse(i,n)];
        rotate(0,1,32);
        rotate(2,3,48,false);
        pair(0,3);pair(1,2);
        for(int k=4;k<n;k*=2) {
            for(int i=0;i<k/2;++i)
                rotate(k+i,2*k-1-i,64-(32/k)*(1+4*reverse(i,k/2)),false);
            for(int d=1;d<=k/4;d*=2) {
                for(int g=0;g<k/(2*d);++g) {
                    int base=k+2*d*g;
                    for(int j=0;j<d;++j) pair(base+j,base+2*d-1-j,g&1);
                }
                if (d==k/4) {
                    for(int j=0;j<d;++j) rotate(2*k-1-d-j,k+d+j,32);
                } else {
                    int groups=k/(8*d);
                    for(int g=0;g<groups;++g) {
                        int phase=64-(16/groups)*(1+4*reverse(g,groups));
                        for(int j=0;j<2*d;++j) {
                            int a=d+4*d*g+j;
                            rotate(2*k-1-a,k+a,phase+64*(j/d));
                        }
                    }
                }
            }
            for(int i=0;i<k;++i)pair(i,2*k-1-i);
        }
    }
    void sine(const int *v,int n) {
        if(n==4) {
            i64 a=v[0],b=v[1],c=v[2],d=v[3];
            i64 x=1321*a+3803*c+2482*d, y=2482*a-1321*c-3803*d, z=3344*b;
            t[0]=rnd(x+z,12); t[1]=rnd(y+z,12);
            t[2]=rnd(3344*(a-c+d),12); t[3]=rnd(x+y-z,12);
            return;
        }
        for(int i=0;i<n;i+=2) {
            t[i]=v[n-1-i]; t[i+1]=v[i];
            rotate(i,i+1,64-(32/n)*(1+2*i));
        }
        for(int d=n/2;d>=2;d/=2) {
            for(int i=0;i<n;i+=d*2) {
                for(int j=0;j<d;++j)pair(i+j,i+j+d);
                int base=i+d;
                if(d==8) {
                    rotate(base,base+1,56); rotate(base+2,base+3,24);
                    rotate(base+5,base+4,8); rotate(base+7,base+6,40);
                } else if (d==4) {
                    rotate(base,base+1,48); rotate(base+3,base+2,16);
                } else rotate(base,base+1,32);
            }
        }
        int out[16];
        for(int i=0;i<n;++i)out[i]=t[reverse(i^(i>>1),n)]*(1-2*(i&1));
        for(int i=0;i<n;++i)t[i]=out[i];
    }
    void one(const int *v,int n,Kernel kernel,int bits,bool lossless,int shift) {
        limit=1<<(bits-1);
        if(lossless) {
            int x=(v[0]>>shift)+(v[1]>>shift), y=(v[2]>>shift)-(v[3]>>shift);
            int mid=(x-y)>>1;
            t[1]=mid-(v[3]>>shift);t[2]=mid-(v[1]>>shift);
            t[0]=x-t[1];t[3]=y+t[2];
        } else if (kernel==DCT) cosine(v,n);
        else if (kernel==ADST) sine(v,n);
        else for(int j=0;j<n;++j)
            t[j]=n==8?2*v[j]:n==32?4*v[j]:rnd(i64(v[j])*(n==4?5793:11586),12);
    }
    void inverse(int *buf,int w,int h,Tx tx,int depth,bool lossless) {
        static constexpr Kernel horizontal[]={DCT,DCT,ADST,ADST,IDENTITY,IDENTITY,DCT,IDENTITY,ADST,IDENTITY,ADST,DCT,ADST,ADST,ADST,ADST};
        static constexpr Kernel vertical[]={DCT,ADST,DCT,ADST,IDENTITY,DCT,IDENTITY,ADST,IDENTITY,ADST,IDENTITY,ADST,DCT,ADST,ADST,ADST};
        bool flipx=tx==HF || tx==DF || tx==FF || tx==AF;
        bool flipy=tx==VF || tx==FD || tx==FF || tx==FA;
        int cols=bigger(depth+6,16), bound=1<<(cols-1);
        bool adjust=w==h*2 || h==w*2;
        int row_shift=lossless?0:adjust?(smaller(w,h)==4?0:1):w==h?smaller(2,log2i(w)-2):smaller(w,h)==4?1:2;
        int tmp[64];
        for(int y=0;y<h;++y) {
            int *row=buf+y*w;
            for(int x=0;x<w;++x)tmp[x]=adjust?rnd(i64(row[x])*2896,12):row[x];
            one(tmp,w,horizontal[tx],depth+8,lossless,2);
            for(int x=0;x<w;++x)row[flipx?w-1-x:x]=clamp(rnd(t[x],row_shift),-bound,bound-1);
        }
        for(int x=0;x<w;++x) {
            for(int y=0;y<h;++y)tmp[y]=buf[y*w+x];
            one(tmp,h,vertical[tx],cols,lossless,0);
            for(int y=0;y<h;++y)buf[y*w+x]=rnd(t[flipy?h-1-y:y],lossless?0:4);
        }
    }
};
}
