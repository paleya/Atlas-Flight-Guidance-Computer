#include "cfd.h"
#include <stdio.h>
int main(void) {
    const float speeds[]={20,50,100,200,300,320,330}, heights[]={100,700,1400,2200};
    for (unsigned i=0;i<7;i++) for (unsigned j=0;j<4;j++) {
        for (int d=-30;d<=30;d++) {
            float f[3],m[3]; if (!cfd_loads((float)d*ROLL_DEG,speeds[i],heights[j],f,m)) return 1;
            for (unsigned n=0;n<6;n++) printf("%u %d %.0f %.0f %.9g\n",n,d,(double)speeds[i],
                (double)heights[j],(double)(n<3 ? f[n] : m[n-3]));
        }
    }
    return 0;
}
