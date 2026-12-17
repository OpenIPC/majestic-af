// See fov.h. Pure: no HAL seam, no motor.

#include "fov.h"

#include <math.h>

double fov_at(double fov_wide, double mag) {
    if (!(fov_wide > 0.0)) {
        return 0.0;
    }
    if (!(mag > 1.0)) {
        return fov_wide;
    }
    double half = fov_wide * M_PI / 360.0;
    return atan(tan(half) / mag) * 360.0 / M_PI;
}

int fov_steps(int travel_steps, double travel_deg, double fov) {
    if (travel_steps <= 0 || !(travel_deg > 0.0) || !(fov > 0.0)) {
        return 0;
    }
    return (int)lround(travel_steps * fov / travel_deg);
}
