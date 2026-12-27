#include "map/render/map_globe_vehicle_color.h"

#include <cstdlib>
#include <iostream>

#define CHECK(condition) do { if (!(condition)) { \
    std::cerr << "Vehicle color failed at line " << __LINE__ << ": " << #condition << '\n'; \
    return EXIT_FAILURE; \
} } while (false)

int main()
{
    using namespace MapGlobeVehicleColor;
    // Untextured glTF paint is a linear factor over white.
    CHECK(multiplySrgb(255,0.5)==188);
    CHECK(multiplySrgb(255,0.18)==118);
    CHECK(multiplySrgb(255,0.04)==56);
    // A textured midtone is multiplied in linear light, not byte space.
    CHECK(multiplySrgb(128,0.5)==92);
    for (int i=0; i<256; ++i) {
        const std::uint8_t pixel = static_cast<std::uint8_t>(i);
        CHECK(multiplySrgb(pixel,1.0)==pixel);
        CHECK(multiplySrgb(pixel,0.0)==0);
        CHECK(multiplySrgb(pixel,-1.0)==0);
        CHECK(multiplySrgb(pixel,2.0)==pixel);
        CHECK(std::abs(linearToSrgb(srgbToLinear(double(pixel)/255.0))-
            double(pixel)/255.0)<1e-10);
    }
    std::cout << "Vehicle glTF linear material factors and sRGB round trips passed\n";
    return EXIT_SUCCESS;
}
