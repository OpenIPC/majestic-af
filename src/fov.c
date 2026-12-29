// See fov.h. Pure: no HAL seam, no motor.

#include "fov.h"

#include <math.h>

double fov_at(double fov_wide, double mag, FovProjection projection) {
    if (!(fov_wide > 0.0)) {
        return 0.0;
    }
    if (!(mag > 1.0)) {
        return fov_wide;
    }
    if (projection == FOV_EQUIDISTANT) {
        return fov_wide / mag;
    }
    double half = fov_wide * M_PI / 360.0;
    return atan(tan(half) / mag) * 360.0 / M_PI;
}

int fov_steps(int travel_steps, double travel_deg, double fov) {
    if (travel_steps <= 0 || !(travel_deg > 0.0) || !(fov > 0.0)) {
        return 0;
    }
    double steps = travel_steps * fov / travel_deg;
    // More than any count could be is no frame: an int cannot hold it.
    return steps < 1e9 ? (int)lround(steps) : 0;
}
