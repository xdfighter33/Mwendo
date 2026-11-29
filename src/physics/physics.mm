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

    positionA_   = [device newBufferWithBytes:initial.position.data() length:positionBytes options:MTLResourceStorageModeShared];
    positionB_   = [device newBufferWithBytes:initial.position.data() length:positionBytes options:MTLResourceStorageModeShared];
    oldPosition_ = [device newBufferWithBytes:initial.old_position.data() length:positionBytes options:MTLResourceStorageModeShared];
    velocity_     = [device newBufferWithBytes:initial.velocity.data() length:positionBytes options:MTLResourceStorageModeShared];
    inverseMass_     = [device newBufferWithBytes:initial.inverse_mass.data() length:initial.inverse_mass.size() * sizeof(float) options:MTLResourceStorageModeShared];
    renderToParticle_= [device newBufferWithBytes:mesh.renderToParticle.data()length:mesh.renderToParticle.size() * sizeof(uint32_t)options:MTLResourceStorageModeShared];
    ContactBuffer_ =   [device newBufferWithLength:contactBytes options:MTLResourceStorageModeShared];


    const auto distances = buildDistanceConstraints(mesh, initial.position);
    distanceConstraintCount_ = distances.particleA.size();

    if(distanceConstraintCount_ > 0) {
       const auto layout = MakeSoALayout<uint32_t,uint32_t, float>(
           distanceConstraintCount_);


      DistanceBuffer_ = [device newBufferWithLength:layout.bytes options:MTLResourceStorageModeShared];


     std::memcpy(static_cast<char*>(DistanceBuffer_.contents) + layout.offsets[0],distances.particleA.data(),distanceConstraintCount_ * sizeof(uint32_t));
     std::memcpy(static_cast<char*>(DistanceBuffer_.contents) + layout.offsets[1],distances.particleB.data(),distanceConstraintCount_ * sizeof(uint32_t));
     std::memcpy(static_cast<char*>(DistanceBuffer_.contents) + layout.offsets[2],distances.restLength.data(),distanceConstraintCount_ * sizeof(float ));

        auto* bytes = static_cast<char*>(DistanceBuffer_.contents);

        auto ParticleAOffset = layout.offsets[0];
        auto ParticleBOffset = layout.offsets[1];
        auto RestLengthOffSet= layout.offsets[2];

        std::memcpy(bytes + ParticleAOffset,distances.particleA.data(),distanceConstraintCount_ * sizeof(uint32_t));
        std::memcpy(bytes + ParticleBOffset,distances.particleB.data(),distanceConstraintCount_ * sizeof(uint32_t));
        std::memcpy(bytes + RestLengthOffSet,distances.restLength.data(),distanceConstraintCount_ * sizeof(uint32_t));

        DistanceBuffer_ = [device newBufferWithLength:layout.bytes options:MTLResourceStorageModeShared];





    }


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
        resetContactPipeline_ = makePipeline(device, library, @"resetContactCount");
        detectionPipeline_ = makePipeline(device, library, @"generateGroundContacts");
        contactPipeline_ = makePipeline(device, library, @"solveContacts");
        DistanceConstraintPipeline_ = makePipeline(device,library,@"DistanceConstraint");
    } catch (...) {
        [integrationPipeline_ release];
        [resetContactPipeline_ release];
        [detectionPipeline_ release];
        [contactPipeline_ release];
        [DistanceConstraintPipeline_ release];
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

    MTL4ArgumentTableDescriptor *descriptor = [MTL4ArgumentTableDescriptor new];
    descriptor.maxBufferBindCount = 6;
    id<MTL4ArgumentTable> table = [device_ newArgumentTableWithDescriptor:descriptor error:nil];
    descriptor.maxBufferBindCount = 10;
    id<MTL4ArgumentTable> contactTable = [device_ newArgumentTableWithDescriptor:descriptor error:nil];
    descriptor.maxBufferBindCount = 6;
    id<MTL4ArgumentTable> DistanceTable = [device_ newArgumentTableWithDescriptor:descriptor error:nil];
    [descriptor release];

    MTLResidencySetDescriptor *residencyDescriptor = [MTLResidencySetDescriptor new];
    id<MTLResidencySet> residency = [device_ newResidencySetWithDescriptor:residencyDescriptor error:nil];
    [residencyDescriptor release];
    id<MTLBuffer> timestep = [device_ newBufferWithBytes:&dt length:sizeof(dt)
                                                options:MTLResourceStorageModeShared];
    const simd_float2 ground = {groundHeight_, particleRadius_};
    id<MTLBuffer> groundParameters = [device_ newBufferWithBytes:&ground length:sizeof(ground)
                                                       options:MTLResourceStorageModeShared];
    if (!table || !contactTable || !residency || !timestep || !groundParameters || !DistanceTable) {
        [table release];
        [contactTable release];
        [residency release];
        [timestep release];
        [groundParameters release];
        [DistanceTable release];
        throw std::runtime_error("Could not create physics frame resources");
    }
    [completion addFeedbackHandler:^(id<MTL4CommitFeedback> feedback) {
        [table release];
        [contactTable release];
        [residency release];
        [timestep release];
        [groundParameters release];
        [DistanceTable release];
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
        [encoder dispatchThreads:MTLSizeMake(count, 1, 1)
           threadsPerThreadgroup:MTLSizeMake(integrationPipeline_.threadExecutionWidth, 1, 1)];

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
        if(body.DistanceBuffer()) {
            const uint64_t distanceBase = body.DistanceBuffer().gpuAddress;
            [DistanceTable setAddress:body.predictedPositionBuffer().gpuAddress atIndex:0];
            [DistanceTable setAddress:body.InverseMassBuffer().gpuAddress atIndex:1];


        }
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

        [encoder setComputePipelineState:contactPipeline_];
        // Dispatch capacity; the shader ignores slots >= the GPU contact count.
        [encoder dispatchThreads:MTLSizeMake(count, 1, 1)
           threadsPerThreadgroup:MTLSizeMake(contactPipeline_.threadExecutionWidth, 1, 1)];

        if(body.DistanceBuffer()) {
            uint64_t base1 = body.DistanceBuffer().gpuAddress;

            [DistanceTable setAddress:body.predictedPositionBuffer().gpuAddress atIndex:0];
            [DistanceTable setAddress:body.InverseMassBuffer().gpuAddress atIndex:1];
            [DistanceTable setAddress:base1 atIndex:2];
            [DistanceTable setAddress:base1 + 16 atIndex:3];
            [DistanceTable setAddress:base1 + 32 atIndex:4];


        }

        const uint32_t solverIterations = 8;
        for(uint32_t iterations = 0; iterations < solverIterations; iterations++) {
            if(body.DistanceBuffer()) {

               [encoder setComputePipelineState:DistanceConstraintPipeline_];
               [encoder setArgumentTable:DistanceTable];

                //Dispatch Threads
                // Exactly one constraint for this initial example.
                [encoder dispatchThreads:MTLSizeMake(1, 1, 1)
                threadsPerThreadgroup:MTLSizeMake(1, 1, 1)];
            }
        }
        body.swapPositionBuffers();
    }

    [encoder barrierAfterStages:MTLStageDispatch beforeQueueStages:MTLStageVertex
              visibilityOptions:MTL4VisibilityOptionDevice];
    [encoder endEncoding];
}

PhysicsWorld::~PhysicsWorld() {
    [integrationPipeline_ release];
    [resetContactPipeline_ release];
    [detectionPipeline_ release];
    [contactPipeline_ release];
    [DistanceConstraintPipeline_ release];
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
}
