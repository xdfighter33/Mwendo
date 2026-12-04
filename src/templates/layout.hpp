#include <array>
#include <algorithm>
#include <cstddef>
#include <cstdint>


template<std::size_t N>
struct SoALayout {
    std::array<std::size_t, N> offsets{};
    std::size_t bytes = 0;
};

template<typename... Types>
SoALayout<sizeof...(Types)> MakeSoALayout(std::size_t count, std::size_t aligment = 16) {
    SoALayout<sizeof...(Types)> result;

    const std::array sizes{sizeof(Types)...};
    const std::array alignments{alignof(Types)...};

    for (std::size_t i{0}; i < sizes.size(); ++i) {

        const auto a = std::max(aligment, alignments[i]);
        result.bytes = ((result.bytes + a - 1) / a) * a;
        result.offsets[i] = result.bytes;
        result.bytes += count * sizes[i];
    }

    return result;
}