// Host-only evaluator: stdin/stdout only. Class 77 is injected in a private build.
#include "control/allocator.h"
#include <cstdio>
int main() {
    using namespace allocator;
    if (!begin(77) || thrusterCount()!=7 || unactuatedMask()) return 1;
    for (int i=0;i<AX_COUNT;++i) std::printf("%.9g ",authority(i));
    std::puts("");
    float d[AX_COUNT];
    while (std::scanf("%f", &d[0])==1) {
        for (int i=1;i<AX_COUNT;++i) if (std::scanf("%f", &d[i])!=1) return 2;
        float out[ALLOC_MAX_THRUSTERS]; auto r=allocate(d,PRIO_UNIFORM,out);
        if (!r.ok || r.refused_mask || out[7]!=0) return 3;
        std::printf("%.9g ",r.scale_translation);
        for (int j=0;j<7;++j) std::printf("%.9g ",out[j]);
        std::puts("");
    }
}
