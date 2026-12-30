#pragma once
#include <Jolt/Jolt.h>
#include <Jolt/Core/Factory.h>
#include <Jolt/RegisterTypes.h>
#include <mutex>
#include <stdexcept>

namespace aowis::physics {
// Jolt's process-wide registration, held by every world and cloth. Only for
// the .cpp files of this directory.
class JoltRuntime {
public:
    JoltRuntime() {
        std::lock_guard<std::mutex> lock(mutex);
        if (users == 0) {
            if (JPH::Factory::sInstance) throw std::runtime_error("Jolt runtime already owned externally");
            JPH::RegisterDefaultAllocator();
            JPH::Factory::sInstance = new JPH::Factory();
            JPH::RegisterTypes();
        }
        ++users;
    }
    ~JoltRuntime() {
        std::lock_guard<std::mutex> lock(mutex);
        if (--users == 0) {
            JPH::UnregisterTypes();
            delete JPH::Factory::sInstance;
            JPH::Factory::sInstance = nullptr;
        }
    }
    JoltRuntime(const JoltRuntime &) = delete;
    JoltRuntime &operator=(const JoltRuntime &) = delete;
private:
    inline static std::mutex mutex;
    inline static unsigned users = 0;
};
}
