#include "physics.hpp"
#include "physics/pbd/pbd.hpp"
#include <stdexcept>
#include <cmath>
#include "physics/pbd/contact_layout.hpp"
#include "templates/layout.hpp"

PhysicsBody::PhysicsBody(id<MTLDevice> device,const MeshData& mesh, const Transform& transform, float inverseMass) {
    Particle initial;
    const simd_float4x4 model = transform.matrix();
    for (const auto& p : mesh.particlePositions) {
        simd_float4 world = simd_mul(model, simd_float4{p[0], p[1], p[2], 1.0f});
        simd_float3 worldPosition = {world.x, world.y, world.z};
        initial.position.push_back(worldPosition);
        initial.old_position.push_back(worldPosition);
        initial.inverse_mass.push_back(inverseMass);
        initial.velocity.push_back(simd_float3{0.0f,0.0f,0.0f});
    }

   const NSUInteger positionBytes =
       initial.position.size() * sizeof(simd_float3);

    const NSUInteger capacity = mesh.particlePositions.size();
    const NSUInteger contactBytes = ContactLayout(capacity).bytes();

    positionA_    = [device newBufferWithBytes:initial.position.data() length:positionBytes options:MTLResourceStorageModeShared];
    positionB_    = [device newBufferWithBytes:initial.position.data() length:positionBytes options:MTLResourceStorageModeShared];
    oldPosition_  = [device newBufferWithBytes:initial.old_position.data() length:positionBytes options:MTLResourceStorageModeShared];
    velocity_     = [device newBufferWithBytes:initial.velocity.data() length:positionBytes options:MTLResourceStorageModeShared];
    inverseMass_     = [device newBufferWithBytes:initial.inverse_mass.data() length:initial.inverse_mass.size() * sizeof(float) options:MTLResourceStorageModeShared];
    renderToParticle_= [device newBufferWithBytes:mesh.renderToParticle.data()length:mesh.renderToParticle.size() * sizeof(uint32_t)options:MTLResourceStorageModeShared];
    ContactBuffer_ =   [device newBufferWithLength:contactBytes options:MTLResourceStorageModeShared];


    //Distance Buffer setup
    const auto distances = buildDistanceConstraints(mesh, initial.position);
    distanceConstraintCount_ = distances.particleA.size();
    const auto layout = MakeSoALayout<uint32_t, uint32_t, float>(distanceConstraintCount_);
    const auto count = static_cast<uint32_t>(distanceConstraintCount_);
    DistanceBuffer_ = [device newBufferWithLength:layout.bytes + sizeof(count) options:MTLResourceStorageModeShared];

    auto* bytes = static_cast<char*>(DistanceBuffer_.contents);
    std::memcpy(bytes + layout.offsets[0], distances.particleA.data(), count * sizeof(uint32_t));
    std::memcpy(bytes + layout.offsets[1], distances.particleB.data(), count * sizeof(uint32_t));
    std::memcpy(bytes + layout.offsets[2], distances.restLength.data(), count * sizeof(float));
    std::memcpy(bytes + layout.bytes, &count, sizeof(count));



    // Bending buffer setup
    const auto bending = buildBendingConstraints(mesh, initial.position);
    const auto bendingCount = static_cast<uint32_t>(bending.particleA.size());
    BendingConstraintCount_ = bendingCount;
    const auto bendingLayout = MakeSoALayout<uint32_t, uint32_t, uint32_t, uint32_t, float, float>(bendingCount);
    BendingBuffer_ = [device newBufferWithLength:bendingLayout.bytes + sizeof(bendingCount)
                                         options:MTLResourceStorageModeShared];
    auto* bendingBytes = static_cast<char*>(BendingBuffer_.contents);
    if (bendingCount) {
        std::memcpy(bendingBytes + bendingLayout.offsets[0], bending.particleA.data(), bendingCount * sizeof(uint32_t));
        std::memcpy(bendingBytes + bendingLayout.offsets[1], bending.particleB.data(), bendingCount * sizeof(uint32_t));
        std::memcpy(bendingBytes + bendingLayout.offsets[2], bending.particleC.data(), bendingCount * sizeof(uint32_t));
        std::memcpy(bendingBytes + bendingLayout.offsets[3], bending.particleD.data(), bendingCount * sizeof(uint32_t));
        std::memcpy(bendingBytes + bendingLayout.offsets[4], bending.stiffness.data(), bendingCount * sizeof(float));
        std::memcpy(bendingBytes + bendingLayout.offsets[5], bending.restAngle.data(), bendingCount * sizeof(float));
    }
    std::memcpy(bendingBytes + bendingLayout.bytes, &bendingCount, sizeof(bendingCount));
    initialPositions_ = std::move(initial.position);
}

void PhysicsBody::reset() {
    const size_t bytes = initialPositions_.size() * sizeof(simd_float3);
    if (bytes == 0) return;
    std::memcpy(positionA_.contents, initialPositions_.data(), bytes);
    std::memcpy(positionB_.contents, initialPositions_.data(), bytes);
    std::memcpy(oldPosition_.contents, initialPositions_.data(), bytes);
    std::memset(velocity_.contents, 0, bytes);
}

void PhysicsWorld::reset() {
    for (PhysicsBody& body : bodies_) body.reset();
}

size_t PhysicsWorld::addBody(const MeshData& mesh,
                             const Transform& transform, float inverseMass) {
    bodies_.emplace_back(device_, mesh, transform, inverseMass);
    return bodies_.size() - 1;
}



namespace {
id<MTLComputePipelineState> makePipeline(id<MTLDevice> device,
                                        id<MTLLibrary> library, NSString *name) {
    id<MTLFunction> function = [library newFunctionWithName:name];
    if (!function)
        throw std::runtime_error(std::string("Missing physics kernel: ") + name.UTF8String);
    NSError *error = nil;
    id<MTLComputePipelineState> pipeline =
        [device newComputePipelineStateWithFunction:function error:&error];
    [function release];
    if (!pipeline)
        throw std::runtime_error(error.localizedDescription.UTF8String
                                 ?: "Physics pipeline creation failed");
    return pipeline;
}
}

PhysicsWorld::PhysicsWorld(id<MTLDevice> device, id<MTLLibrary> library)
    : device_(device) {
    try {
        integrationPipeline_ = makePipeline(device, library, @"integrateParticles");
        reconstructionPipeline_ = makePipeline(device, library, @"reconstructVelocity");
        resetContactPipeline_ = makePipeline(device, library, @"resetContactCount");
        detectionPipeline_ = makePipeline(device, library, @"generateGroundContacts");
        contactPipeline_ = makePipeline(device, library, @"solveContacts");
        DistanceConstraintPipeline_ = makePipeline(device,library,@"DistanceConstraint");
        BendingConstraintPipeline_ = makePipeline(device,library,@"BendingConstraint");
    } catch (...) {
        [integrationPipeline_ release];
        [reconstructionPipeline_ release];
        [resetContactPipeline_ release];
        [detectionPipeline_ release];
        [contactPipeline_ release];
        [DistanceConstraintPipeline_ release];
        [BendingConstraintPipeline_ release];
        throw;
    }
}

void PhysicsWorld::setGroundPlane(float height, float particleRadius) {
    if (!std::isfinite(height) || !std::isfinite(particleRadius) || particleRadius < 0)
        throw std::invalid_argument("Ground height and nonnegative radius must be finite");
    groundHeight_ = height;
    particleRadius_ = particleRadius;
}

void PhysicsWorld::encodeStep(id<MTL4CommandBuffer> command, float dt,
                              MTL4CommitOptions *completion) {
    if (!completion)
        throw std::invalid_argument("Physics encoding requires submission completion options");


    if (!(dt > 0.0f) || !std::isfinite(dt)) return;

    MTL4ArgumentTableDescriptor *descriptor = [MTL4ArgumentTableDescriptor new];
    descriptor.maxBufferBindCount = 6;
    id<MTL4ArgumentTable> table = [device_ newArgumentTableWithDescriptor:descriptor error:nil];
    descriptor.maxBufferBindCount = 10;
    id<MTL4ArgumentTable> contactTable = [device_ newArgumentTableWithDescriptor:descriptor error:nil];
    descriptor.maxBufferBindCount = 6;
    id<MTL4ArgumentTable> DistanceTable = [device_ newArgumentTableWithDescriptor:descriptor error:nil];
    descriptor.maxBufferBindCount = 9;
    id<MTL4ArgumentTable> BendingTable = [device_ newArgumentTableWithDescriptor:descriptor error:nil];


    [descriptor release];

    MTLResidencySetDescriptor *residencyDescriptor = [MTLResidencySetDescriptor new];
    id<MTLResidencySet> residency = [device_ newResidencySetWithDescriptor:residencyDescriptor error:nil];
    [residencyDescriptor release];
    id<MTLBuffer> timestep = [device_ newBufferWithBytes:&dt length:sizeof(dt)
                                                options:MTLResourceStorageModeShared];
    const simd_float2 ground = {groundHeight_, particleRadius_};
    id<MTLBuffer> groundParameters = [device_ newBufferWithBytes:&ground length:sizeof(ground)
                                                       options:MTLResourceStorageModeShared];
    if (!table || !contactTable || !residency || !timestep || !groundParameters || !DistanceTable || !BendingTable) {
        [table release];
        [contactTable release];
        [residency release];
        [timestep release];
        [groundParameters release];
        [DistanceTable release];
        [BendingTable release];
        throw std::runtime_error("Could not create physics frame resources");
    }
    [completion addFeedbackHandler:^(id<MTL4CommitFeedback> feedback) {
        [table release];
        [contactTable release];
        [residency release];
        [timestep release];
        [groundParameters release];
        [DistanceTable release];
        [BendingTable release];
    }];
    [residency addAllocation:timestep];
    [residency addAllocation:groundParameters];
    for (const PhysicsBody& body : bodies_) {
        [residency addAllocation:body.positionBuffer()];
        [residency addAllocation:body.predictedPositionBuffer()];
        [residency addAllocation:body.Old_positionBuffer()];
        [residency addAllocation:body.InverseMassBuffer()];
        [residency addAllocation:body.VelocityBuffer()];
        [residency addAllocation:body.ContactBuffer()];
        if(body.DistanceBuffer())
            [residency addAllocation:body.DistanceBuffer()];
        if (body.BendingBuffer())
            [residency addAllocation:body.BendingBuffer()];
    }
    [residency commit];
    [command useResidencySet:residency];

    id<MTL4ComputeCommandEncoder> encoder = [command computeCommandEncoder];
    [encoder barrierAfterQueueStages:MTLStageDispatch | MTLStageVertex
                       beforeStages:MTLStageDispatch
                  visibilityOptions:MTL4VisibilityOptionDevice];
    [table setAddress:timestep.gpuAddress atIndex:5];
    [contactTable setAddress:groundParameters.gpuAddress atIndex:9];

    for (PhysicsBody& body : bodies_) {
        const NSUInteger count = body.particleCount();
        if (count == 0) continue;
        [table setAddress:body.positionBuffer().gpuAddress atIndex:0];
        [table setAddress:body.predictedPositionBuffer().gpuAddress atIndex:1];
        [table setAddress:body.Old_positionBuffer().gpuAddress atIndex:2];
        [table setAddress:body.InverseMassBuffer().gpuAddress atIndex:3];
        [table setAddress:body.VelocityBuffer().gpuAddress atIndex:4];
        [encoder setComputePipelineState:integrationPipeline_];
        [encoder setArgumentTable:table];
        // Integration Step -> throw barrier after this
        [encoder dispatchThreads:MTLSizeMake(count, 1, 1)
           threadsPerThreadgroup:MTLSizeMake(integrationPipeline_.threadExecutionWidth, 1, 1)];

        [encoder barrierAfterEncoderStages:MTLStageDispatch
                 beforeEncoderStages:MTLStageDispatch
                 visibilityOptions:MTL4VisibilityOptionDevice];
        const ContactLayout layout(count);
        const uint64_t base = body.ContactBuffer().gpuAddress;
        [contactTable setAddress:body.predictedPositionBuffer().gpuAddress atIndex:0];
        [contactTable setAddress:body.InverseMassBuffer().gpuAddress atIndex:1];
        [contactTable setAddress:base + layout.particleIndex() atIndex:2];
        [contactTable setAddress:base + layout.normalX() atIndex:3];
        [contactTable setAddress:base + layout.normalY() atIndex:4];
        [contactTable setAddress:base + layout.normalZ() atIndex:5];
        [contactTable setAddress:base + layout.planeOffset() atIndex:6];
        [contactTable setAddress:base + layout.radius() atIndex:7];
        [contactTable setAddress:base + layout.count() atIndex:8];
        [encoder setArgumentTable:contactTable];
        // Reset on the GPU each step, avoiding CPU writes to in-flight storage.
        [encoder setComputePipelineState:resetContactPipeline_];
        [encoder dispatchThreads:MTLSizeMake(1, 1, 1)
           threadsPerThreadgroup:MTLSizeMake(1, 1, 1)];
        [encoder barrierAfterEncoderStages:MTLStageDispatch beforeEncoderStages:MTLStageDispatch
                  visibilityOptions:MTL4VisibilityOptionDevice];

        [encoder setComputePipelineState:detectionPipeline_];
        [encoder dispatchThreads:MTLSizeMake(count, 1, 1)
           threadsPerThreadgroup:MTLSizeMake(detectionPipeline_.threadExecutionWidth, 1, 1)];
        [encoder barrierAfterEncoderStages:MTLStageDispatch beforeEncoderStages:MTLStageDispatch
                  visibilityOptions:MTL4VisibilityOptionDevice];

        if(body.DistanceBuffer()) {

            const auto Distancelayout = MakeSoALayout<uint32_t,uint32_t,float>(body.distanceConstraintCount());
            uint64_t base1 = body.DistanceBuffer().gpuAddress;

            [DistanceTable setAddress:body.predictedPositionBuffer().gpuAddress atIndex:0];
            [DistanceTable setAddress:body.InverseMassBuffer().gpuAddress atIndex:1];

            [DistanceTable setAddress:base1 + Distancelayout.offsets[0] atIndex:2];
            [DistanceTable setAddress:base1 + Distancelayout.offsets[1] atIndex:3];
            [DistanceTable setAddress:base1 + Distancelayout.offsets[2] atIndex:4];
            [DistanceTable setAddress:base1 + Distancelayout.bytes atIndex:5];
        }
        if(body.BendingBuffer()) {
            const auto bendingLayout = MakeSoALayout<uint32_t, uint32_t, uint32_t, uint32_t, float, float>(body.bendingConstraintCount());
            const uint64_t bendingBase = body.BendingBuffer().gpuAddress;

            [BendingTable setAddress:body.predictedPositionBuffer().gpuAddress atIndex:0];
            [BendingTable setAddress:body.InverseMassBuffer().gpuAddress atIndex:1];
            // Packed arrays: particle A, B, C, D, stiffness, rest angle.
            for (NSUInteger i = 0; i < bendingLayout.offsets.size(); ++i) {
                [BendingTable setAddress:bendingBase + bendingLayout.offsets[i] atIndex:2 + i];
            }
            [BendingTable setAddress:bendingBase + bendingLayout.bytes atIndex:8];
        }

        //Gaus seideil Loop (Will change to jacobian)
         // const uint32_t solverIterations = 8;
            for(uint32_t iterations{0}; iterations < solverIterations; iterations++) {
                 if (body.distanceConstraintCount() > 0 ) {
                [encoder setComputePipelineState:DistanceConstraintPipeline_];
                [encoder setArgumentTable:DistanceTable];
                [encoder barrierAfterEncoderStages:MTLStageDispatch
                         beforeEncoderStages:MTLStageDispatch
                         visibilityOptions:MTL4VisibilityOptionDevice];

                [encoder dispatchThreads:MTLSizeMake(1, 1, 1)
                   threadsPerThreadgroup:MTLSizeMake(1, 1, 1)];
                }

                if(body.bendingConstraintCount() > 0 ) {
                    [encoder setComputePipelineState:BendingConstraintPipeline_];
                    [encoder setArgumentTable:BendingTable];
                    [encoder barrierAfterEncoderStages:MTLStageDispatch
                             beforeEncoderStages:MTLStageDispatch
                             visibilityOptions:MTL4VisibilityOptionDevice];
                    [encoder dispatchThreads:MTLSizeMake(1, 1, 1)
                        threadsPerThreadgroup:MTLSizeMake(1, 1, 1)];
                }


                [encoder setComputePipelineState:contactPipeline_];
                [encoder setArgumentTable:contactTable];
                  [encoder barrierAfterEncoderStages:MTLStageDispatch
                         beforeEncoderStages:MTLStageDispatch
                         visibilityOptions:MTL4VisibilityOptionDevice];
                // Dispatch capacity; the shader ignores slots >= the GPU contact count.
                [encoder dispatchThreads:MTLSizeMake(count, 1, 1)
                threadsPerThreadgroup:MTLSizeMake(contactPipeline_.threadExecutionWidth, 1, 1)];
            }

        // Read the final constraint corrections before swapping the start and solved buffers.
        [encoder barrierAfterEncoderStages:MTLStageDispatch beforeEncoderStages:MTLStageDispatch
                         visibilityOptions:MTL4VisibilityOptionDevice];
        [encoder setComputePipelineState:reconstructionPipeline_];
        [encoder setArgumentTable:table];
        [encoder dispatchThreads:MTLSizeMake(count, 1, 1)
           threadsPerThreadgroup:MTLSizeMake(reconstructionPipeline_.threadExecutionWidth, 1, 1)];

        body.swapPositionBuffers();
    }


    [encoder barrierAfterStages:MTLStageDispatch beforeQueueStages:MTLStageVertex
              visibilityOptions:MTL4VisibilityOptionDevice];
    [encoder endEncoding];
}

PhysicsWorld::~PhysicsWorld() {
    [integrationPipeline_ release];
    [reconstructionPipeline_ release];
    [resetContactPipeline_ release];
    [detectionPipeline_ release];
    [contactPipeline_ release];
    [DistanceConstraintPipeline_ release];
    [BendingConstraintPipeline_ release];
}

PhysicsBody::~PhysicsBody() {
    [positionA_ release];
    [positionB_ release];
    [oldPosition_ release];
    [inverseMass_ release];
    [renderToParticle_ release];
    [velocity_ release];
    [ContactBuffer_ release];
    [DistanceBuffer_ release];
    [BendingBuffer_ release];
}
