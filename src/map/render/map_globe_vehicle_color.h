#ifndef MAP_GLOBE_VEHICLE_COLOR_H
#define MAP_GLOBE_VEHICLE_COLOR_H

#include <algorithm>
#include <cmath>
#include <cstdint>

// glTF stores baseColorFactor in linear light but base colour textures
// encode RGB in sRGB. Alpha is always linear.
namespace MapGlobeVehicleColor
{
inline double srgbToLinear(double value)
{
    value = std::clamp(value,0.0,1.0);
    return value <= 0.04045 ? value/12.92 : std::pow((value+0.055)/1.055,2.4);
}

inline double linearToSrgb(double value)
{
    value = std::clamp(value,0.0,1.0);
    return value <= 0.0031308 ? 12.92*value : 1.055*std::pow(value,1.0/2.4)-0.055;
}

inline std::uint8_t multiplySrgb(std::uint8_t encoded, double linearFactor)
{
    return static_cast<std::uint8_t>(std::lround(255.0*linearToSrgb(
        srgbToLinear(double(encoded)/255.0)*std::clamp(linearFactor,0.0,1.0))));
}
}
#endif
