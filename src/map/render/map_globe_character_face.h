#ifndef MAP_GLOBE_CHARACTER_FACE_H
#define MAP_GLOBE_CHARACTER_FACE_H

#include "map/render/map_globe_vehicle_asset.h"

#include <array>
#include <optional>
#include <random>
#include <vector>

// Life in the face of a figure: it blinks, glances about, looks at who looks
// at it and turns the head along, breathes, and its expression changes a
// little. Turns joints of the head on top of any pose; a figure without them
// stays as it is. Independent of physics, input and the GPU.
//
// Joints below "head", without a turn of their own at rest, "_L" and "_R" each:
// "eye"; "lid_top", "lid_fold" and "lid_bottom" about the middle of the eye,
// shut at 40, 20 and -10 degrees; "brow_inner", "brow_outer", "mouth_corner";
// and one "jaw".
class MapGlobeCharacterFace
{
public:
    // Finds the joints. The number tells figures apart, so that they do not blink together.
    void bind(const MapGlobeVehicleAsset &asset, unsigned number);
    void clear() { *this = {}; }
    bool alive() const { return this->bound; }
    // Skin matrices of the pose to be shown; camera and pose in the model's
    // (GLB) axes. Effort: 0 at rest to 1 out of breath; breath: air in the chest, 0 to 1,
    // for the mouth.
    void advance(double seconds, std::vector<QMatrix4x4> &skin, const std::optional<QVector3D> &camera, double effort, double breath = 0.0);

    // 0 open, 1 shut.
    double blink() const { return this->shut; }
    // Of the eyes against the body at rest, degrees to his right and down.
    double gazeYawDeg() const { return this->gaze[0]; }
    double gazePitchDeg() const { return this->gaze[1]; }
    bool looksAtCamera() const { return this->at_camera; }

    static constexpr double FarthestLookM = 12.0;
    static constexpr double WidestLookDeg = 65.0;

private:
    using Angles = std::array<double, 2>; // yaw, pitch
    double random(double from, double to);
    void startBlink();
    void chooseGaze(bool camera_seen, double effort);
    void advanceBlink(double seconds);
    void move(std::vector<QMatrix4x4> &skin, int slot, const QMatrix4x4 &motion) const;

    struct Side { int eye = -1, lid_top = -1, lid_fold = -1, lid_bottom = -1, brow_inner = -1, brow_outer = -1, mouth_corner = -1; };
    std::array<Side, 2> sides; // left, right
    int jaw = -1;
    int head = -1;
    std::vector<int> head_slots; // the head and all it carries
    std::vector<QVector3D> places; // of the joints at rest
    bool bound = false;

    std::mt19937 dice;
    double clock_s = 0.0;
    double until_blink_s = 2.0;
    double blink_s = -1.0; // since it began, negative without
    bool blink_again = false;
    double shut = 0.0;
    double until_glance_s = 0.0;
    bool at_camera = false;
    Angles glance{}; // chosen, against the body or against the camera's place
    Angles gaze{};
    Angles head_turn{};
    double smile = 0.0;
    double brow = 0.0;
};

#endif // MAP_GLOBE_CHARACTER_FACE_H
