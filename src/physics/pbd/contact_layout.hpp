#pragma once
#include <cstddef>
#include <cstdint>

// Backend-independent SoA offsets in one allocation. Each array starts on a
// 16-byte boundary; capacity is one contact per particle for one ground plane.
struct ContactLayout {
    std::size_t stride;
    explicit ContactLayout(std::size_t capacity)
        : stride((capacity * sizeof(float) + 15) & ~std::size_t(15)) {}
    std::size_t particleIndex() const { return 0; }
    std::size_t normalX() const { return stride; }
    std::size_t normalY() const { return stride * 2; }
    std::size_t normalZ() const { return stride * 3; }
    std::size_t planeOffset() const { return stride * 4; }
    std::size_t radius() const { return stride * 5; }
    std::size_t count() const { return stride * 6; }
    std::size_t bytes() const { return count() + sizeof(std::uint32_t); }
};
