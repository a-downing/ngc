#pragma once

// Include in exactly one translation unit of the disposable Linux diagnostic.
// Tag ordinary C++ allocations by synchronous NRT solve. Ignore releases of
// older allocations, including the preceding search's prefix cache.
#include <algorithm>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <new>

namespace history {
    struct alignas(std::max_align_t) Header {
        std::size_t generation;
        std::size_t size;
    };

    inline thread_local std::size_t generation = 0;
    inline thread_local std::size_t live = 0;
    inline thread_local std::size_t peak = 0;
    inline thread_local bool recording = false;

    struct Scope {
        std::size_t loaded = 0;

        Scope() {
            ++generation;
            live = peak = 0;
            recording = true;
        }

        ~Scope() {
            recording = false;
            std::fprintf(stderr, "WORK loaded=%zu peak=%zu remaining=%zu\n", loaded, peak, live);
        }
    };
}

void *operator new(std::size_t size) {
    using namespace history;
    if (size > std::numeric_limits<std::size_t>::max() - sizeof(Header)) {
        throw std::bad_alloc();
    }
    auto *header = static_cast<Header *>(std::malloc(sizeof(Header) + size));
    if (!header) {
        throw std::bad_alloc();
    }
    *header = {recording ? generation : 0, size};
    if (recording) {
        live += size;
        peak = std::max(peak, live);
    }

    return header + 1;
}

void operator delete(void *pointer) noexcept {
    using namespace history;
    if (pointer) {
        auto *header = static_cast<Header *>(pointer) - 1;
        if (recording && header->generation == generation) {
            live -= header->size;
        }
        std::free(header);
    }
}

void operator delete(void *pointer, std::size_t) noexcept {
    ::operator delete(pointer);
}
