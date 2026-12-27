#pragma once
#include <QVector3D>
#include <QtMath>
#include <cmath>

inline QVector3D mapBgfxHillshadeLightEnu()
{
    const double azimuth = qDegreesToRadians(315.0);
    const double altitude = qDegreesToRadians(45.0);
    return {float(std::cos(altitude) * std::sin(azimuth)),
            float(std::cos(altitude) * std::cos(azimuth)),
            float(std::sin(altitude))};
}
