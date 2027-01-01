#pragma once

#include "jolt_runtime.h"

#include <Jolt/Physics/Collision/CollisionGroup.h>
#include <Jolt/Physics/Collision/GroupFilter.h>

#include <cstddef>
#include <vector>

namespace aowis::physics {
// Parts that touch in the first place do not push each other away, and neither
// does the vehicle that somebody falls off.
class RagdollFilter final : public JPH::GroupFilter {
public:
    RagdollFilter(JPH::CollisionGroup::GroupID own, std::size_t count);
    bool CanCollide(const JPH::CollisionGroup &a, const JPH::CollisionGroup &b) const override;
    void setTouching(std::size_t a, std::size_t b);
    void setThrough(JPH::CollisionGroup::GroupID vehicle) { this->through = vehicle; }

private:
    JPH::CollisionGroup::GroupID own;
    JPH::CollisionGroup::GroupID through = JPH::CollisionGroup::cInvalidGroup;
    std::size_t count;
    std::vector<bool> touching;
};
}
