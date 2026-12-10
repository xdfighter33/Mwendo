#pragma once
#import <Metal/Metal.h>
#include "mesh/mesh.hpp"
#include "scene/Scene.hpp"
#include "pbd/pbd.hpp"
#include <deque>


class PhysicsBody {
public:
    PhysicsBody(id<MTLDevice> device, const MeshData& mesh, const Transform& transform, float inverseMass = 1.0f);
    ~PhysicsBody();
    PhysicsBody(const PhysicsBody &) = delete;
    PhysicsBody &operator=(const PhysicsBody &) = delete;

    void reset();
    void swapPositionBuffers() {
        std::swap(positionA_, positionB_);
    }


    id<MTLBuffer> positionBuffer() const { return positionA_; }
    id<MTLBuffer> predictedPositionBuffer() const { return positionB_; }
    id<MTLBuffer> Old_positionBuffer() const { return oldPosition_; }
    id<MTLBuffer> InverseMassBuffer() const { return inverseMass_; }
    id<MTLBuffer> VelocityBuffer() const { return velocity_; }
    id<MTLBuffer> ContactBuffer() const { return ContactBuffer_; }

    id<MTLBuffer> DistanceBuffer() const { return DistanceBuffer_; }
    id<MTLBuffer> BendingBuffer() const { return BendingBuffer_; }
    id<MTLBuffer> renderToParticleBuffer() const {
        return renderToParticle_;
    }
    size_t particleCount() const {
        return positionA_.length / sizeof(simd_float3);
    }
    size_t distanceConstraintCount() const { return distanceConstraintCount_; }
    size_t bendingConstraintCount() const { return BendingConstraintCount_; }
private:
    /*
      id<MTLBuffer> pos_x = nil;
      id<MTLBuffer> pos_y = nil;
      id<MTLBuffer> pos_z = nil;
      id<MTLBuffer> old_pos_x = nil;
      id<MTLBuffer> old_pos_y = nil;
      id<MTLBuffer> old_pos_z = nil;
      id<MTLBuffer> vel_x = nil;
      id<MTLBuffer> vel_y = nil;
      id<MTLBuffer> vel_z = nil;

      id<MTLBuffer> Inverse_mass = nil

      */
    std::vector<simd_float3> initialPositions_;
    id<MTLBuffer> positionA_   = nil;
    id<MTLBuffer> positionB_   = nil;
    id<MTLBuffer> oldPosition_ = nil;
    id<MTLBuffer> velocity_     = nil;
    id<MTLBuffer> inverseMass_ = nil;
    id<MTLBuffer> renderToParticle_ = nil;
    id<MTLBuffer> ContactBuffer_ = nil;
    id<MTLBuffer> DistanceBuffer_ = nil;
    id<MTLBuffer> BendingBuffer_   = nil;
    size_t  distanceConstraintCount_;
    size_t  BendingConstraintCount_;
};

class PhysicsWorld {
public:
    explicit PhysicsWorld(id<MTLDevice> device, id<MTLLibrary> library);
    size_t addBody(const MeshData& mesh, const Transform& transform, float inverseMass = 1.0f);
    const PhysicsBody& body(size_t id) const { return bodies_.at(id); }
    //Gonna eventually add a Prepare & execute Constraints 
    // Pass the options used to submit command. Releases frame resources on completion.
    void encodeStep(id<MTL4CommandBuffer> command, float dt, MTL4CommitOptions *completion);
    void reset();
    ~PhysicsWorld();
    void setGroundPlane(float height, float particleRadius);

private:
    id<MTLDevice> device_;
    id<MTLComputePipelineState> reconstructionPipeline_ = nil;
    id<MTLComputePipelineState> integrationPipeline_ = nil;
    id<MTLComputePipelineState> contactPipeline_     = nil;
    id<MTLComputePipelineState> detectionPipeline_ = nil;
    id<MTLComputePipelineState> resetContactPipeline_ = nil;
    id<MTLComputePipelineState> DistanceConstraintPipeline_ = nil;
    id<MTLComputePipelineState> BendingConstraintPipeline_ = nil;
    float groundHeight_ = -1.2f; // Matches the demo room floor.
    float particleRadius_ = 0.05f;

    std::deque<PhysicsBody> bodies_;
};


