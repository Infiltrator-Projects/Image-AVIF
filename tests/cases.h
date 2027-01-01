// SPDX-License-Identifier: GPL-3.0-or-later
static const char fixture[]="tests/coast.avif";

static void verify_image(const char *name,unsigned width,unsigned height,uint32_t expected) {
    FILE *f=fopen(name,"rb");
    assert(f);
    unsigned char bytes[16384];
    size_t len=fread(bytes,1,sizeof bytes,f);
    assert(feof(f) && !ferror(f));
    fclose(f);
    unsigned *pixels=NULL,w=0,h=0;
    assert(read_picture(bytes,len,&pixels,&w,&h,0)==0);
    assert(w==width && h==height);
    uint32_t hash=2166136261u;
    const unsigned char *raw=(const unsigned char *)pixels;
    for(size_t i=0;i<(size_t)width*height*4;++i)hash=(hash^raw[i])*16777619u;
    assert(hash==expected);
    free(pixels);
    assert(read_picture(bytes,len/2,&pixels,&w,&h,0)!=0);
}
static void cases(void) {
    verify_image("tests/coast.avif",320,180,0x2b43e8dbu);
    verify_image("tests/tiles.avif",640,360,0xf8ba6a11u);
    verify_image("tests/copy.avif",640,360,0x5b20ff69u);
    verify_image("tests/mono.avif",141,97,0xd4027775u);
    verify_image("tests/lossless10.avif",141,97,0x8bd88952u);
    verify_image("tests/twelve.avif",141,97,0x7eeced51u);
    verify_image("tests/alpha.avif",4,2,0x2be1bf33u);
}
