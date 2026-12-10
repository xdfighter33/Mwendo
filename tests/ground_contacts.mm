#import <Foundation/Foundation.h>
#import <Metal/Metal.h>
#include <simd/simd.h>
#include <cmath>
#include <cstring>
#include <iostream>
#include <vector>
#include "physics/pbd/contact_layout.hpp"

int main(int argc, char **argv) {
    @autoreleasepool {
        if (argc < 2 || argv[1] == NULL) {
            std::cerr << "Usage: " << argv[0] << " <path-to-metallib>\n";
            return 1;
        }
        id<MTLDevice> device = MTLCreateSystemDefaultDevice();
        if (!device) return 77;
        NSError *error = nil;
        id<MTLLibrary> library = [device newLibraryWithURL:
            [NSURL fileURLWithPath:[NSString stringWithUTF8String:argv[1]]] error:&error];
        if (!library) { std::cerr << error.localizedDescription.UTF8String; return 1; }
        auto pipeline = [&](NSString *name) {
            id<MTLFunction> function = [library newFunctionWithName:name];
            id<MTLComputePipelineState> result =
                [device newComputePipelineStateWithFunction:function error:&error];
            [function release];
            return result;
        };
        id<MTLComputePipelineState> reset = pipeline(@"resetContactCount");
        id<MTLComputePipelineState> detect = pipeline(@"generateGroundContacts");
        id<MTLComputePipelineState> solve = pipeline(@"solveContacts");
        if (!reset || !detect || !solve) return 1;
        constexpr NSUInteger capacity = 257;
        ContactLayout layout(capacity);
        id<MTLBuffer> positions = [device newBufferWithLength:capacity * sizeof(simd_float3)
                                                    options:MTLResourceStorageModeShared];
        id<MTLBuffer> masses = [device newBufferWithLength:capacity * sizeof(float)
                                                 options:MTLResourceStorageModeShared];
        id<MTLBuffer> contacts = [device newBufferWithLength:layout.bytes()
                                                   options:MTLResourceStorageModeShared];
        const simd_float2 ground = {-1.2f, 0.05f};
        id<MTLBuffer> parameters = [device newBufferWithBytes:&ground length:sizeof(ground)
                                                     options:MTLResourceStorageModeShared];
        id<MTLCommandQueue> queue = [device newCommandQueue];
        const NSUInteger offsets[] = {layout.particleIndex(), layout.normalX(), layout.normalY(),
            layout.normalZ(), layout.planeOffset(), layout.radius(), layout.count()};
        auto p = static_cast<simd_float3*>(positions.contents);
        auto w = static_cast<float*>(masses.contents);
        auto data = static_cast<char*>(contacts.contents);
        // Poisoned storage, full capacity, empty list after full list, mixed/pinned.
        std::memset(data, 0xcd, layout.bytes());
        for (int pass = 0; pass < 3; ++pass) {
            std::vector<float> initialY(capacity);
            unsigned expectedCount = 0;
            for (unsigned i = 0; i < capacity; ++i) {
                p[i] = {float(i), pass == 1 ? 2.0f : -2.0f, -3.0f};
                w[i] = (pass == 2 && i % 2 == 0) ? 0.0f : 1.0f;
                initialY[i] = p[i].y;
                if (w[i] > 0 && p[i].y < ground.x + ground.y) ++expectedCount;
            }
            id<MTLCommandBuffer> command = [queue commandBuffer];
            for (auto state : {reset, detect, solve}) {
                id<MTLComputeCommandEncoder> encoder = [command computeCommandEncoder];
                [encoder setComputePipelineState:state];
                [encoder setBuffer:positions offset:0 atIndex:0];
                [encoder setBuffer:masses offset:0 atIndex:1];
                for (NSUInteger j = 0; j < 7; ++j)
                    [encoder setBuffer:contacts offset:offsets[j] atIndex:j + 2];
                [encoder setBuffer:parameters offset:0 atIndex:9];
                NSUInteger n = state == reset ? 1 : capacity;
                [encoder dispatchThreads:MTLSizeMake(n, 1, 1)
                   threadsPerThreadgroup:MTLSizeMake(state == reset ? 1 : state.threadExecutionWidth, 1, 1)];
                [encoder endEncoding];
            }
            [command commit];
            [command waitUntilCompleted];
            if (command.status == MTLCommandBufferStatusError) {
                std::cerr << command.error.localizedDescription.UTF8String; return 1;
            }
            unsigned count = *reinterpret_cast<uint32_t*>(data + layout.count());
            if (count != expectedCount) { std::cerr << "Contact count mismatch\n"; return 1; }
            std::vector<bool> seen(capacity);
            for (unsigned j = 0; j < count; ++j) {
                unsigned i = reinterpret_cast<uint32_t*>(data)[j];
                if (i >= capacity || seen[i] || w[i] == 0) return 1;
                seen[i] = true;
                if (reinterpret_cast<float*>(data + layout.normalY())[j] != 1.0f ||
                    reinterpret_cast<float*>(data + layout.planeOffset())[j] != ground.x ||
                    reinterpret_cast<float*>(data + layout.radius())[j] != ground.y) return 1;
            }
            for (unsigned i = 0; i < capacity; ++i) {
                float expected = w[i] > 0 ? std::max(initialY[i], ground.x + ground.y) : initialY[i];
                if (std::abs(p[i].y - expected) > 1e-5f || p[i].x != float(i) || p[i].z != -3.0f)
                    { std::cerr << "Position mismatch\n"; return 1; }
            }
        }
        [queue release]; [parameters release]; [contacts release];
        [positions release]; [masses release];
        [reset release]; [detect release]; [solve release];
        [library release]; [device release];
        std::cout << "Ground contact GPU checks passed\n";
    }
}

