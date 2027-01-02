#ifndef K64_PROBE_I2C_H
#define K64_PROBE_I2C_H

// Uses the caller's u8, u32, CY and poll_inputs() definitions.
#define I ((volatile u8 *)(0x40066000u + (bus<<12)))
#define C I[2]
#define S I[3]
#define D I[4]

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
#endif
