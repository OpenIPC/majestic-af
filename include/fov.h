// How many head steps turn the picture by its own width or height, from the
// head's travel and the lens's field of view: what ` frame=WxH` on the
// capability line says, so a client can centre a point of the picture with one
// counted move per axis (ONVIF RelativeMove in TranslationSpaceFov).

#ifndef MAJESTIC_AF_FOV_H
#define MAJESTIC_AF_FOV_H

// How the field of view narrows as the lens zooms in. A rectilinear lens keeps
// straight lines straight, and the tangent of its half-angle shrinks with the
// magnification. A wide lens with strong barrel distortion maps the angle from
// the centre about linearly onto the picture, so its whole angle shrinks with
// the magnification.
typedef enum { FOV_RECTILINEAR, FOV_EQUIDISTANT } FovProjection;

// The field of view, in degrees, of a lens whose widest is `fov_wide` at
// magnification `mag` (below 1 is taken as 1).
double fov_at(double fov_wide, double mag, FovProjection projection);

// The steps that turn the head by `fov` degrees, on an axis that turns
// `travel_deg` degrees in `travel_steps` steps; 0 where any of them is unknown
// (not above 0), and where that is more steps than an int holds.
int fov_steps(int travel_steps, double travel_deg, double fov);

#endif
