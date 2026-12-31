// FRDM-K64F, run from SRAM following a debug reset. No flash operations.
typedef unsigned char u8;
typedef unsigned int u32;
#define REG(a) (*(volatile u32 *)(a))
#define CY REG(0xe0001004)
#define R ((volatile u32 *)0x20008000)
#define I ((volatile u8 *)(0x40066000u + (bus<<12)))
#define C I[2]
#define S I[3]
#define D I[4]
#include "quadrature.h"
#define ENC 0x454e4334u
#define M1_AB ((REG(0x400ff090)>>2)&3) // GPIOC PDIR, C2/C3
#define M2_AB ((REG(0x400ff050)>>2)&3) // GPIOB PDIR, B2/B3
static void enc_init(void) {
    REG(0x40048038)|=1u<<10; // PORTB, PORTC already enabled
    REG(0x400ff094)&=~12u;
    REG(0x400ff054)&=~12u;
    REG(0x4004b008)=REG(0x4004b00c)=0x100;
    REG(0x4004a008)=REG(0x4004a00c)=0x100;
    u32 before=CY;
    while (CY-before<21000) {}
    R[44]=M1_AB;
    R[48]=M2_AB;
    R[52]=CY;
    R[43]=ENC;
}
// Store the loop number and byte before publishing the monotonic producer count.
static void poll_inputs(void) {
    if (R[43]==ENC) {
        u32 now=CY, gap=now-R[52];
        R[52]=now;
        if (gap>R[53]) R[53]=gap;
        decode(R+44,M1_AB);
        decode(R+48,M2_AB);
    }
    if (R[41]!=4) return;
    volatile u8 *uart=(void*)0x4006d000;
    u8 status=uart[4];
    if (status&0x2f) {
        u8 b=uart[7];
        if (status&15) R[40]++;
        if (status&32) {
            unsigned n=R[39];
            ((volatile u32 *)0x20009000)[n&4095]=(R[4]<<8)|b;
            R[39]=n+1;
        }
    }
}
static int wait_byte(unsigned bus) {
    u32 then=CY;
    while (!(S&2)) {
        poll_inputs();
        if (CY-then>60000) return 1;
    }
    u8 s=S;
    S=0x12;
    return s&16 ? 2 : 0;
}
static int send(unsigned bus, u8 value) {
    D=value;
    int e=wait_byte(bus);
    return e ? e : (S&1 ? 3 : 0);
}
static int transfer(unsigned bus,u8 addr,u8 reg,u8 *data,int n,int write) {
    u32 then=CY;
    while (S&32) { poll_inputs(); if (CY-then>60000) return 4; }
    S=0x12;
    C=0xb0;
    int e=send(bus,addr<<1);
    if (!e) e=send(bus,reg);
    if (!e && write) {
        for (int i=0;i<n&&!e;i++) e=send(bus,data[i]);
    } else if (!e) {
        C=0xb4;
        e=send(bus,(addr<<1)|1);
        if (!e) {
            C=n==1 ? 0xa8 : 0xa0;
            (void)D;
            for (int i=0;i<n;i++) {
                e=wait_byte(bus);
                if (e) break;
                if (i==n-2) C=0xa8;
                if (i==n-1) C=0x88;
                data[i]=D;
            }
        }
    }
    C=0x80;
    if (e) { C=0; S=0x12; C=0x80; }
    return e;
}
static int checked(unsigned bus,u8 addr,u8 reg,u8 *data,int n,int write) {
    int e=transfer(bus,addr,reg,data,n,write);
    if (e) {
        if (!R[5]) { R[6]=R[4]; R[7]=(bus<<24)|(addr<<16)|(reg<<8)|e; }
        R[5]++;
    }
    return e;
}
__attribute__((section(".text.start"),used)) void start(void) {
    __asm volatile("cpsid i");
    volatile unsigned short *wd=(void*)0x40052000;
    wd[7]=0xc520; wd[7]=0xd928; wd[0]=0x1d2;
    REG(0xe000edfc)|=1u<<24;
    REG(0xe0001000)|=1;
    REG(0x40048038)|=(1<<11)|(1<<13);
    REG(0x40048034)|=3<<6;
    REG(0x4004d060)=REG(0x4004d064)=0x520; // E24/25 ALT5 open drain
    REG(0x4004b028)=REG(0x4004b02c)=0x223; // C10/11 ALT2, weak pull-ups
    R[2]=REG(0x40048044);
    for (unsigned bus=0; bus<2; bus++) {
        C=0; I[1]=0x16; S=0x12; C=0x80;
    }
    u32 t=CY;
    while (CY-t<2100000) {}
    for (unsigned bus=0; bus<2; bus++) {
        const u8 addresses[]={0x1c,0x1d,0x1e,0x1f,0x20,0x21,0x60};
        for (int j=0;j<7;j++) {
            u8 v=0;
            int e=transfer(bus,addresses[j],j<4?13:j<6?12:0,&v,1,0);
            R[16+bus*7+j]=(e<<8)|v;
        }
    }
    R[3]=1;
    unsigned mode=R[0], bus=R[1];
    if (!mode) for (;;) {}
    if (bus>1 || R[16+7*bus+2]!=0xc7 || R[16+7*bus+4]!=0xd7) for (;;) {}
    unsigned mb=R[30];
    if (mode==2 && (mb>1 || R[16+7*mb+6]>255)) for (;;) {}
    // PCA9685 register auto-increment. No motor supply or windings attached.
    u8 v=0;
    if (mode==2) {
        v=0x21;
        if (checked(mb,0x60,0,&v,1,1) || checked(mb,0x60,0,&v,1,0) || v!=0x21) for (;;) {}
    }
    v=0;
    if (checked(bus,0x1e,42,&v,1,1) || checked(bus,0x20,19,&v,1,1)) for (;;) {}
    v=0x19; // accelerometer 100 Hz
    if (checked(bus,0x1e,42,&v,1,1)) for (;;) {}
    v=0x0e; // gyro 100 Hz
    if (checked(bus,0x20,19,&v,1,1)) for (;;) {}
    // Optional passive HC-05 monitor. PTC16 = UART3_RX, leave TX undriven.
    volatile u8 *uart=(void*)0x4006d000;
    unsigned monitor=R[38]==0x48433035;
    if (monitor) {
        REG(0x40048034)|=1u<<13;
        REG(0x4004b040)=0x303;
        uart[3]=0;
        uart[0]=0;
        uart[1]=137; // nominal 20.97 MHz bus / (16 * 137), ~9600 baud
        uart[2]=0;
        uart[3]=4;
        R[41]=uart[3];
    }
    if (mode==2 && monitor && R[42]==ENC) enc_init();
    R[3]=2;
    t=CY;
    while (CY-t<4200000) poll_inputs();
    t=CY;
    for (;;) {
        if (monitor) {
            if (R[4]>=29900) for (;;) {} // Backup stop if the USB host drops out.
            poll_inputs();
        }
        u32 now=CY;
        if (now-t<209715) continue;
        t+=209715;
        R[4]++;
        for (int j=0;j<2;j++) {
            u8 addr=j?0x20:0x1e, b[7];
            if (!checked(bus,addr,0,b,7,0)) {
                R[8+j]++;
                if (b[0]&8) R[10+j]++;
                for (int k=0;k<3;k++) R[32+3*j+k]=(b[2*k+1]<<8)|b[2*k+2];
            }
            if (!checked(bus,addr,j?12:13,&v,1,0) && v!=(j?0xd7:0xc7)) R[12+j]++;
        }
        if (mode==2) {
            const u8 channels[]={8,10,9,13,11,12};
            u8 zero[4]={0,0,0,0x10}; // full off
            for (int j=0;j<3;j++) {
                u8 ch=channels[j+3*(R[4]%2)];
                if (!checked(mb,0x60,6+4*ch,zero,4,1)) R[14]++;
            }
        }
        if (mode==2 && !checked(mb,0x60,0,&v,1,0) && v!=0x21) R[31]++;
        if (CY-now>R[15]) R[15]=CY-now;
    }
}
