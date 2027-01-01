// NOTE: this file is compiled without RTTI on GCC/Clang like Jolt itself (see
// cmake/aowis_render_jolt.cmake).
#include "ragdoll_filter.h"

namespace aowis::physics {
RagdollFilter::RagdollFilter(JPH::CollisionGroup::GroupID own, std::size_t count)
    : own(own), count(count), touching(count * count, false)
{
}

bool RagdollFilter::CanCollide(const JPH::CollisionGroup &a, const JPH::CollisionGroup &b) const
{
    if (a.GetGroupID() == this->own && b.GetGroupID() == this->own)
        return !this->touching[a.GetSubGroupID() * this->count + b.GetSubGroupID()];
    const JPH::CollisionGroup::GroupID other = a.GetGroupID() == this->own ? b.GetGroupID() : a.GetGroupID();
    if (other != JPH::CollisionGroup::cInvalidGroup && other == this->through)
        return false;
    // Two who sat close together on the same vehicle come apart first.
    const JPH::CollisionGroup &theirs = a.GetGroupID() == this->own ? b : a;
    const RagdollFilter *const filter = theirs.GetGroupFilter() != nullptr && other != JPH::CollisionGroup::cInvalidGroup
        ? static_cast<const RagdollFilter *>(theirs.GetGroupFilter()) : nullptr;
    return filter == nullptr || this->through == JPH::CollisionGroup::cInvalidGroup || filter->through != this->through;
}

void RagdollFilter::setTouching(std::size_t a, std::size_t b)
{
    this->touching[a * this->count + b] = this->touching[b * this->count + a] = true;
}
}
