#ifndef BENCH_ATTITUDE_H
#define BENCH_ATTITUDE_H

typedef struct { float x, y, z; } Vec;
typedef struct { float x, y, z, w; } Quat;

static inline float norm2(Vec v) { return v.x*v.x + v.y*v.y + v.z*v.z; }

static inline Quat normalize(Quat q) {
    float scale = 1.f / __builtin_sqrtf(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w);
    return (Quat){q.x*scale, q.y*scale, q.z*scale, q.w*scale};
}

static inline Vec unit(Vec v) {
    float scale = 1.f / __builtin_sqrtf(norm2(v));
    return (Vec){v.x*scale, v.y*scale, v.z*scale};
}

/* q rotates body vectors into world coordinates. */
static inline Quat align_up(Vec a) {
    Vec v = unit(a);
    return v.z < -.99999f ? (Quat){1, 0, 0, 0} :
           normalize((Quat){v.y, -v.x, 0, 1 + v.z});
}

static inline Vec body_up(Quat q) {
    return (Vec){2*(q.x*q.z - q.w*q.y), 2*(q.y*q.z + q.w*q.x),
                 1 - 2*(q.x*q.x + q.y*q.y)};
}

static inline Quat update_pose(Quat q, Vec g, Vec a, float dt) {
    float a2 = norm2(a);
    if (a2 > .81f && a2 < 1.21f) {
        Vec u = unit(a), v = body_up(q);
        /* Measured up crossed with predicted up, expressed in body axes. */
        g.x += 2*(u.y*v.z - u.z*v.y);
        g.y += 2*(u.z*v.x - u.x*v.z);
        g.z += 2*(u.x*v.y - u.y*v.x);
    }
    float h = .5f * dt;
    return normalize((Quat){
        q.x + h*( q.w*g.x + q.y*g.z - q.z*g.y),
        q.y + h*( q.w*g.y + q.z*g.x - q.x*g.z),
        q.z + h*( q.w*g.z + q.x*g.y - q.y*g.x),
        q.w + h*(-q.x*g.x - q.y*g.y - q.z*g.z),
    });
}

#endif
