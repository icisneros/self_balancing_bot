#include <assert.h>
#include "quadrature.h"

int main(void) {
    const unsigned cycle[] = {0, 1, 3, 2};
    for (unsigned i = 0; i < 4; i++) {
        unsigned wheel[4] = {cycle[i]};
        decode(wheel, cycle[i]);
        assert(!wheel[1] && !wheel[2] && !wheel[3]);
        for (unsigned j = 1; j <= 4; j++)
            decode(wheel, cycle[(i+j)%4]);
        assert(wheel[1] == 4 && wheel[2] == 4 && !wheel[3]);
        for (unsigned j = 1; j <= 8; j++)
            decode(wheel, cycle[(i+8-j)%4]);
        assert(wheel[1] == -4u && wheel[2] == 12 && !wheel[3]);
        decode(wheel, cycle[i]^3);
        assert(wheel[0] == (cycle[i]^3) && wheel[1] == -4u &&
               wheel[2] == 12 && wheel[3] == 1);
    }
}
