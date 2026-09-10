// Copyright (c) 2010 NaturalMotion.  All Rights Reserved.
// Not to be copied, adapted, modified, used, distributed, sold,
// licensed or commercially exploited in any manner without the
// written consent of NaturalMotion.
//
// All non public elements of this software are the confidential
// information of NaturalMotion and may not be disclosed to any
// person nor used for any purpose not expressly approved by
// NaturalMotion in writing.

//----------------------------------------------------------------------------------------------------------------------
#include "physics/Karma/mrPhysicsRigKarma.h"
#include "physics/Karma/mrPhysicsSceneKarma.h"
#include "physics/Karma/mrPhysicsDriverDataKarma.h"

#if defined(NM_HOST_CELL_PPU)
  #include <sys/process.h>
  SYS_PROCESS_PARAM (1001, 98304) // increase the primary ppu thread stack size from 64k to 96k 
                                  // to avoid physx3 simulate() running out of stack space.
#endif
//----------------------------------------------------------------------------------------------------------------------

// This rig ID must start at 1, because the default value that dynamic objects ignore is 0. If the
// game deletes and inits rigs more than 2^32 times this will be a problem. See MORPH-11270
static int g_rigID = 1; 

namespace MR
{
//----------------------------------------------------------------------------------------------------------------------
bool locatePhysicsRigDefKarma(uint32_t NMP_USED_FOR_ASSERTS(assetType), void* assetMemory)
{
  NMP_ASSERT(assetType == Manager::kAsset_PhysicsRigDef);
  PhysicsRigDef* physicsRigDef = (PhysicsRigDef*)assetMemory;
  bool result = physicsRigDef->locate();
  if (result)
  {
    return locateDriverDataKarma(physicsRigDef);
  }

  return false;
}

//----------------------------------------------------------------------------------------------------------------------
void PhysicsRigKarma::init(PhysicsRigKarma* physicsRigKarma)
{
  physicsRigKarma->m_rigID = g_rigID++;
  physicsRigKarma->m_characterControllerActor = 0;
  physicsRigKarma->m_kinematicPose.identity();
  physicsRigKarma->m_desiredJointProjectionLinearTolerance = FLT_MAX;
  physicsRigKarma->m_desiredJointProjectionAngularTolerance = NM_PI;
  physicsRigKarma->m_desiredJointProjectionIterations = 0;

  NMP_ASSERT(physicsRigKarma->m_registeredJoints.getNumUsedSlots() == 0);
}

//----------------------------------------------------------------------------------------------------------------------
void PhysicsRigKarma::setKinematicPos(const NMP::Vector3& pos)
{
  m_kinematicPose.translation() = pos;
  if (!isReferenced())
  {
    makeKinematic(true);
  }
}

//----------------------------------------------------------------------------------------------------------------------
PhysicsRigKarma::PartKarma::PartKarma()
{
  m_rigidBody = 0;
  m_currentSkinWidthIncrease = 0.0f;
  m_isBeingKeyframed = false;
  m_SKDeviation = 0.0f;
  m_SKDeviationAngle = 0.0f;
}

//----------------------------------------------------------------------------------------------------------------------
void PhysicsRigKarma::PartKarma::addVelocityChange(const NMP::Vector3& velChange, const NMP::Vector3& worldPos, float angularMultiplier)
{
  MR::addVelocityChangeToBody(m_rigidBody, velChange, worldPos, angularMultiplier);
}

//----------------------------------------------------------------------------------------------------------------------
void PhysicsRigKarma::PartKarma::addImpulse(const NMP::Vector3 &impulse)
{
  MR::addImpulseToBody(m_rigidBody, impulse);
}

//----------------------------------------------------------------------------------------------------------------------
void PhysicsRigKarma::PartKarma::addTorqueImpulse(const NMP::Vector3& torqueImpulse)
{
  MR::addTorqueImpulseToBody(m_rigidBody, torqueImpulse);
}

//----------------------------------------------------------------------------------------------------------------------
void PhysicsRigKarma::PartKarma::addTorque(const NMP::Vector3& torque)
{
  MR::addTorqueToBody(m_rigidBody, torque);
}

//----------------------------------------------------------------------------------------------------------------------
void PhysicsRigKarma::PartKarma::addForce(const NMP::Vector3 &force)
{
  MR::addForceToBody(m_rigidBody, force);
}

//----------------------------------------------------------------------------------------------------------------------
void PhysicsRigKarma::PartKarma::addLinearVelocityChange(const NMP::Vector3& velChange)
{
  MR::addLinearVelocityChangeToBody(m_rigidBody, velChange);
}

//----------------------------------------------------------------------------------------------------------------------
void PhysicsRigKarma::PartKarma::addAngularAcceleration(const NMP::Vector3& angularAcceleration)
{
  MR::addAngularAccelerationToBody(m_rigidBody, angularAcceleration);
}

//----------------------------------------------------------------------------------------------------------------------
PhysicsRigKarmaArticulation* PhysicsRigKarma::getPhysicsRigKarmaArticulation()
{
  return (PhysicsRigKarmaArticulation*) this;
}

//----------------------------------------------------------------------------------------------------------------------
PhysicsRigKarma::PartKarma* PhysicsRigKarma::getPartKarma(uint32_t index)
{
  return (PhysicsRigKarma::PartKarma*) getPart(index);
}

//----------------------------------------------------------------------------------------------------------------------
const PhysicsRigKarma::PartKarma* PhysicsRigKarma::getPartKarma(uint32_t index) const
{
  return (const PhysicsRigKarma::PartKarma*) getPart(index);
}

//----------------------------------------------------------------------------------------------------------------------
float PhysicsRigKarma::PartKarma::getSKDeviation() const
{
  // Note that the deviation is only set when actually being soft keyframed
  if (!m_isBeingKeyframed || isKinematic())
    return 0.0;
  return m_SKDeviation;
}

//----------------------------------------------------------------------------------------------------------------------
float PhysicsRigKarma::PartKarma::getSKDeviationAngle() const
{
  // Note that the deviation is only set when actually being soft keyframed
  if (!m_isBeingKeyframed || isKinematic())
    return 0.0;
  return m_SKDeviationAngle;
}

//----------------------------------------------------------------------------------------------------------------------
PhysicsRigKarma::JointKarma::JointKarma(const PhysicsSixDOFJointDef* const def)
: m_def(def)
{
  NMP_ASSERT(def); // Null check.

  if (def)
  {
    m_modifiableLimits = def->m_hardLimits.getModifiableLimits();
  }

#if defined(MR_OUTPUT_DEBUGGING)
  // Initialise serialization data.
  updateSerializeTxFrameData();
#endif // MR_OUTPUT_DEBUGGING
}


//----------------------------------------------------------------------------------------------------------------------
void PhysicsRigKarma::JointKarma::clampToLimits(
  NMP::Quat& orientation,
  float limitFrac,
  const NMP::Quat* origQ) const
{
  if (origQ)
    m_modifiableLimits.clampToLimits(orientation, limitFrac, *m_def, *origQ);
  else
    m_modifiableLimits.clampToLimits(orientation, limitFrac, *m_def);
}

//----------------------------------------------------------------------------------------------------------------------
void PhysicsRigKarma::JointKarma::expandLimits(const NMP::Quat& orientation)
{
  m_modifiableLimits.expand(orientation, *m_def);
}

//----------------------------------------------------------------------------------------------------------------------
void PhysicsRigKarma::JointKarma::scaleLimits(float scaleFactor)
{
  m_modifiableLimits.scale(scaleFactor);
}

//----------------------------------------------------------------------------------------------------------------------
void PhysicsRigKarma::JointKarma::resetLimits()
{
#if defined(MR_OUTPUT_DEBUGGING)
  // Copy current limits used this frame into frame data cache before they are reset so that they can be made availible
  // to the debug render system later in the update.
  updateSerializeTxFrameData();
#endif // MR_OUTPUT_DEBUGGING

  m_modifiableLimits.setSwingLimit(
    m_def->m_hardLimits.getSwing1Limit(), 
    m_def->m_hardLimits.getSwing2Limit());
  m_modifiableLimits.setTwistLimit(
    m_def->m_hardLimits.getTwistLimitLow(), 
    m_def->m_hardLimits.getTwistLimitHigh());
}

#if defined(MR_OUTPUT_DEBUGGING)
//----------------------------------------------------------------------------------------------------------------------
uint32_t PhysicsRigKarma::JointKarma::serializeTxFrameData(
  void*     outputBuffer,
  uint32_t  NMP_USED_FOR_ASSERTS(outputBufferSize)) const
{
  uint32_t dataSize = sizeof(PhysicsSixDOFJointFrameData);

  if (outputBuffer)
  {
    NMP_ASSERT(outputBufferSize >= dataSize);

    PhysicsSixDOFJointFrameData* frameData = reinterpret_cast<PhysicsSixDOFJointFrameData*>(outputBuffer);

    *frameData = m_serializeTxFrameData;

    PhysicsSixDOFJointFrameData::endianSwap(frameData);
  }

  return dataSize;
}

//----------------------------------------------------------------------------------------------------------------------
void PhysicsRigKarma::JointKarma::updateSerializeTxFrameData()
{
  m_serializeTxFrameData.m_jointType = PhysicsJointFrameData::JOINT_TYPE_SIX_DOF;

  m_serializeTxFrameData.m_swing1Limit = m_modifiableLimits.getSwing1Limit();
  m_serializeTxFrameData.m_swing2Limit = m_modifiableLimits.getSwing2Limit();
  m_serializeTxFrameData.m_twistLimitLow = m_modifiableLimits.getTwistLimitLow();
  m_serializeTxFrameData.m_twistLimitHigh = m_modifiableLimits.getTwistLimitHigh();
}
#endif // MR_OUTPUT_DEBUGGING

//----------------------------------------------------------------------------------------------------------------------
float PhysicsRigKarma::getMaxSKDeviation() const
{
  float maxDeviation = 0.0f;
  for (uint32_t i = 0; i < getNumParts(); ++i)
  {
    const PhysicsRigKarma::PartKarma *part = getPartKarma(i);
    float SKDeviation = part->getSKDeviation();

    if (SKDeviation > maxDeviation)
      maxDeviation = SKDeviation;
  }
  return maxDeviation;
}

//----------------------------------------------------------------------------------------------------------------------
void PhysicsRigKarma::receiveImpulse(int32_t inputPartIndex,
                                      const NMP::Vector3& inputPosition,
                                      const NMP::Vector3& inputDirection,
                                      float inputLocalMagnitude,
                                      float inputLocalAngularMultiplier,
                                      float inputLocalResponseRatio,
                                      float inputFullBodyMagnitude,
                                      float inputFullBodyAngularMultiplier,
                                      float inputFullBodyLinearMultiplier,
                                      float inputFullBodyResponseRatio,
                                      bool positionInWorldSpace,
                                      bool directionInWorldSpace,
                                      bool applyAsVelocityChange)
{
  bool invalidInputPartIndex = inputPartIndex < 0 || inputPartIndex >= (int32_t) getNumParts();
  if (invalidInputPartIndex)
  {
    inputPartIndex = 0;
    inputLocalMagnitude = 0.0f;
  }

  MR::PhysicsRigKarma::PartKarma* hitPart = getPartKarma(inputPartIndex);
  MdtBodyID rigidBody = hitPart->getRigidBody();

  NMP::Matrix34 bodyToWorld;
  MR::getBodyGlobalPoseTM(rigidBody, bodyToWorld);

  // Get the world space position
  NMP::Vector3 positionWorld = inputPosition;
  if (!positionInWorldSpace)
  {
    // Local space positions are specified relative to the COM, not the body, position.
    NMP::Matrix34 bodyCOMToWorld = bodyToWorld;
    bodyCOMToWorld.translation() = MR::getBodyCOMPos(rigidBody);
    bodyCOMToWorld.transformVector(positionWorld);
  }

  // Get world space direction
  NMP::Vector3 directionWorld = inputDirection;
  if (!directionInWorldSpace)
  {
      bodyToWorld.rotateVector(directionWorld);
  }

  float totalRigMass = calculateMass();
  float averagePartMass = totalRigMass / getNumParts();

  // Here we apply the impulse to the part, scaled according to distribution
  if (inputLocalMagnitude != 0.0f)
  {
    // World space impulse or velocity change
    NMP::Vector3 impulseWorld = directionWorld * inputLocalMagnitude;

    float hitPartMass = hitPart->getMass();
    float multiplier = powf(hitPartMass / averagePartMass, inputLocalResponseRatio);

    if (applyAsVelocityChange == false)
    {
      // impulse
      MR::addImpulseToBody(
        rigidBody, 
        impulseWorld * multiplier, 
        positionWorld, 
        inputLocalAngularMultiplier);
    }
    else if (applyAsVelocityChange == true)
    {
      // velocity change
      MR::addVelocityChangeToBody(
        rigidBody, 
        impulseWorld * multiplier, 
        positionWorld);
    }
  }

  // Apply the impulse to the character as a whole, treating it as a rigid body with the
  // character's COM and inertia properties.
  if (inputFullBodyMagnitude != 0.0f)
  {
    // World space impulse or velocity change
    NMP::Vector3 impulseWorld = directionWorld * inputFullBodyMagnitude;

    NMP::Matrix34 invInertiaWorld = calculateGlobalInertiaTensor();
    invInertiaWorld.invert3x3();
    NMP::Vector3  COMPositionWorld = calculateCentreOfMass();

    NMP::Vector3 impulsePositionRelCOMPositionWorld = 
      invalidInputPartIndex ? NMP::Vector3::InitZero : positionWorld - COMPositionWorld;

    if (applyAsVelocityChange == true)
    {
      // If applying velocity changes we need to convert impulseWorld into a real impulse (rather
      // than velocity change). This is done using the same equations as found in collision
      // response code - i.e. relating a required change in velocity in a certain direction to
      // an impulse.

      float velChangePerUnitImpulse =  
        (1.0f / totalRigMass) + 
        NMP::vDot(directionWorld, 
        NMP::vCross(invInertiaWorld.getRotatedVector(NMP::vCross(impulsePositionRelCOMPositionWorld, 
        directionWorld)), 
        impulsePositionRelCOMPositionWorld));

      impulseWorld = impulseWorld / velChangePerUnitImpulse;
    }

    // Apply the impulse by calculating the response of a rigid body with the mass/inertia
    // properties of the physics rig
    {
      NMP::Vector3 linearVelocityChange = impulseWorld/totalRigMass;
      NMP::Vector3 angularImpulse = NMP::vCross(impulsePositionRelCOMPositionWorld, impulseWorld);
      NMP::Vector3 angularVelocityChange = angularImpulse;
      angularVelocityChange.rotate(invInertiaWorld);

      // apply the multipliers, and also the distribution
      linearVelocityChange *= inputFullBodyLinearMultiplier;
      angularVelocityChange *= inputFullBodyAngularMultiplier;

      for (uint32_t iPart = 0; iPart < getNumParts(); ++iPart)
      {
        MR::PhysicsRigKarma::PartKarma* part = getPartKarma(iPart);

        float partMass = part->getMass();
        float multiplier = powf(partMass / averagePartMass, inputFullBodyResponseRatio);

        // add angular velocity due to torque
        MR::addAngularVelocityChangeToBody(part->getRigidBody(), angularVelocityChange * multiplier);

        // Add linear velocity due to linear push and torque around COM
        NMP::Vector3 partCOMOffset = part->getCOMPosition() - COMPositionWorld;
        NMP::Vector3 rotationalLinearVelocityChange = NMP::vCross(angularVelocityChange, partCOMOffset);
        MR::addLinearVelocityChangeToBody(
          part->getRigidBody(), 
          (linearVelocityChange + rotationalLinearVelocityChange) * multiplier);
      }
    }
  } // inputDistribution > 0
} 

//----------------------------------------------------------------------------------------------------------------------
void PhysicsRigKarma::receiveTorqueImpulse(
  int32_t inputPartIndex,
  const NMP::Vector3& inputDirection,
  float inputLocalMagnitude,
  float inputLocalResponseRatio,
  float inputFullBodyMagnitude,
  float inputFullBodyResponseRatio,
  bool directionInWorldSpace,
  bool applyAsVelocityChange)
{
  bool invalidInputPartIndex = inputPartIndex < 0 || inputPartIndex >= (int32_t) getNumParts();
  if (invalidInputPartIndex)
  {
    inputPartIndex = 0;
    inputLocalMagnitude = 0.0f;
  }

  MR::PhysicsRigKarma::PartKarma* hitPart = getPartKarma(inputPartIndex);
  MdtBodyID rigidBody = hitPart->getRigidBody();

  NMP::Matrix34 bodyToWorld;
  MR::getBodyGlobalPoseTM(rigidBody, bodyToWorld);

  // Get world space direction
  NMP::Vector3 directionWorld = inputDirection;
  if (!directionInWorldSpace)
  {
      bodyToWorld.rotateVector(directionWorld);
  }

  float totalRigMass = calculateMass();
  float averagePartMass = totalRigMass / getNumParts();

  // Here we apply the impulse to the part, scaled according to distribution
  if (inputLocalMagnitude != 0.0f)
  {
    // World space impulse or velocity change
    NMP::Vector3 torqueImpulseWorld = directionWorld * inputLocalMagnitude;

    float hitPartMass = hitPart->getMass();
    float multiplier = powf(hitPartMass / averagePartMass, inputLocalResponseRatio);

    if (applyAsVelocityChange == false)
    {
      // impulse
      MR::addTorqueImpulseToBody(
        rigidBody, 
        torqueImpulseWorld * multiplier);
    }
    else if (applyAsVelocityChange == true)
    {
      // velocity change
      MR::addAngularVelocityChangeToBody(
        rigidBody, 
        torqueImpulseWorld * multiplier);
    }
  }

  // Apply the impulse to the character as a whole, treating it as a rigid body with the
  // character's COM and inertia properties.
  if (inputFullBodyMagnitude != 0.0f)
  {
    // World space impulse or velocity change
    NMP::Vector3 torqueImpulseWorld = directionWorld * inputFullBodyMagnitude;

    NMP::Matrix34 invInertiaWorld = calculateGlobalInertiaTensor();
    invInertiaWorld.invert3x3();
    NMP::Vector3  COMPositionWorld = calculateCentreOfMass();

    // Apply the impulse by calculating the response of a rigid body with the mass/inertia
    // properties of the physics rig
    {
      NMP::Vector3 angularVelocityChange = 
        applyAsVelocityChange ? torqueImpulseWorld : invInertiaWorld.getRotatedVector(torqueImpulseWorld);

      for (uint32_t iPart = 0; iPart < getNumParts(); ++iPart)
      {
        MR::PhysicsRigKarma::PartKarma* part = getPartKarma(iPart);

        float partMass = part->getMass();
        float multiplier = powf(partMass / averagePartMass, inputFullBodyResponseRatio);

        // add angular velocity due to torque
        MR::addAngularVelocityChangeToBody(part->getRigidBody(), angularVelocityChange * multiplier);

        // Add linear velocity due to linear push and torque around COM
        NMP::Vector3 partCOMOffset = part->getCOMPosition() - COMPositionWorld;
        NMP::Vector3 rotationalLinearVelocityChange = NMP::vCross(angularVelocityChange, partCOMOffset);
        MR::addLinearVelocityChangeToBody(
          part->getRigidBody(), 
          rotationalLinearVelocityChange * multiplier);
      }
    }
  } // inputDistribution > 0
} 

//----------------------------------------------------------------------------------------------------------------------
void PhysicsRigKarma::setSkinWidthIncrease(uint32_t partIndex, float skinWidthIncrease)
{
  PartKarma *partPhysX = getPartKarma(partIndex);
  // Note that if a skin width increase is in use, then it will end up getting set and then returned
  // to zero each update. However, this will prevent excessive calls in the normal cases.
  if (partPhysX->m_currentSkinWidthIncrease == skinWidthIncrease)
  {
    return;
  }

  // Only allow increases, unless this is supposed to reset to the authored value
  if (partPhysX->m_currentSkinWidthIncrease > skinWidthIncrease && skinWidthIncrease != 0.0f)
  {
    return;
  }
  //not much to be done here anymore...
}

//----------------------------------------------------------------------------------------------------------------------
void PhysicsRigKarma::scaleFrictionOnPart(const int32_t partIndex, const float frictionScale)
{
  const MR::PhysicsRigDef::Part& partDef = m_physicsRigDef->m_parts[partIndex];

  // Build a list of all the material id's that belong to this part.
  int32_t materialID[MAX_SHAPES_IN_VOLUME];
  int32_t materialIDCount = 0;

  for (int32_t i = 0; i < partDef.volume.numSpheres; ++i)
  {
    materialID[materialIDCount++] = partDef.volume.spheres[i].materialID;
  }

  for (int32_t i = 0; i < partDef.volume.numBoxes; ++i)
  {
    materialID[materialIDCount++] = partDef.volume.boxes[i].materialID;
  }

  for (int32_t i = 0; i < partDef.volume.numCapsules; ++i)
  {
    materialID[materialIDCount++] = partDef.volume.capsules[i].materialID;
  }

  // Scale the static and dynamic friction on all the materials in the list.
  //for (int32_t i = 0; i < materialIDCount; ++i)
  //{
  //  NMP_ASSERT(materialID[i] < static_cast<int32_t>(m_physicsRigDef->getNumMaterials()));
  //  const MR::PhysicsRigDef::Part::Material& materialDef = m_physicsRigDef->m_materials[materialID[i]];
  //
  //  physx::PxMaterial* const material = m_materials[materialID[i]];
  //  material->setStaticFriction(materialDef.friction * frictionScale);
  //  PhysicsMaterialDriverDataPhysX3* driverData = static_cast<PhysicsMaterialDriverDataPhysX3*>(materialDef.driverData);
  //  material->setDynamicFriction(driverData->m_dynamicFriction * frictionScale);
  //}
}

//----------------------------------------------------------------------------------------------------------------------
physx::PxMaterial* PhysicsRigKarma::createMaterial(const PhysicsRigDef::Part::Material& material)
{
  PhysicsMaterialDriverDataPhysX3* driverData = (PhysicsMaterialDriverDataPhysX3*)material.driverData;

  physx::PxPhysics& physics = PxGetPhysics();
  physx::PxMaterial* result = physics.createMaterial(material.friction, driverData->m_dynamicFriction, material.restitution);

  result->setFrictionCombineMode(driverData->m_frictionCombineMode);
  result->setRestitutionCombineMode(driverData->m_restitutionCombineMode);

  if (driverData->m_disableStrongFriction)
  {
    result->setFlag(physx::PxMaterialFlag::eDISABLE_STRONG_FRICTION, true);
  }

  return result;
}

//----------------------------------------------------------------------------------------------------------------------
void PhysicsRigKarma::registerJointOnRig(MdtSkeletalID joint)
{
  MdtLimitActivateMotor
  if (!m_registeredJoints.replace(joint, true))
  {
    m_registeredJoints.insert(joint, true);
  }
}

//----------------------------------------------------------------------------------------------------------------------
void PhysicsRigKarma::deRegisterJointOnRig(physx::PxD6Joint* joint)
{
  if (!m_registeredJoints.erase(joint))
  {
    NMP_ASSERT_FAIL_MSG("Tried to deregister an unregistered joint");
  }
}

//----------------------------------------------------------------------------------------------------------------------
void PhysicsRigKarma::updateRegisteredJoints()
{
  RegisteredJoints::value_walker it = m_registeredJoints.walker();
  while (it.next())
  {
    bool registered = it();
    if (!registered)
    {
      // The joint hasn't been deregistered, and it wasn't updated, so it needs to be released.
      physx::PxD6Joint* joint = it.key();
      joint->release();
      m_registeredJoints.erase(joint);
      // Erasing invalidates the walker so just start again
      it.reset();
    }
  }

  // Now clear the entries ready for the next update
  it.reset();
  while (it.next())
  {
    it() = false;
  }
}

//----------------------------------------------------------------------------------------------------------------------
void PhysicsRigKarma::requestJointProjectionParameters(int iterations, float linearTolerance, float angularTolerance)
{
  if (iterations > 0)
  {
    if (iterations > m_desiredJointProjectionIterations)
    {
      m_desiredJointProjectionIterations = iterations;
    }
    if (linearTolerance < m_desiredJointProjectionLinearTolerance)
    {
      m_desiredJointProjectionLinearTolerance = linearTolerance;
    }
    if (angularTolerance < m_desiredJointProjectionAngularTolerance)
    {
      m_desiredJointProjectionAngularTolerance = angularTolerance;
    }
  }
}

//----------------------------------------------------------------------------------------------------------------------
void PhysicsRigKarma::addQueryFilterFlagToParts(uint32_t word0, uint32_t word1, uint32_t word2, uint32_t word3)
{
  for (uint32_t iPart = 0; iPart < getNumParts(); ++iPart)
  {
    MR::PhysicsRigKarma::PartKarma* part = getPartKarma(iPart);
    physx::PxRigidBody* rigidBody = part->getRigidBody();

    physx::PxU32 numShapes = rigidBody->getNbShapes();
    for (physx::PxU32 iShape = 0 ; iShape != numShapes ; ++iShape)
    {
      physx::PxShape* shape = 0;
      rigidBody->getShapes(&shape, 1, iShape);
      physx::PxFilterData filterData = shape->getQueryFilterData();
      filterData.word0 |= word0;
      filterData.word1 |= word1;
      filterData.word2 |= word2;
      filterData.word3 |= word3;
      shape->setQueryFilterData(filterData);
    }
  }
}



PhysicsRigKarmaActorData::ActorToPhysicsRigKarmaActorData* PhysicsRigKarmaActorData::m_actorToMorphemeMap = 0;
uint32_t PhysicsRigKarmaActorData::m_actorMapRefCount = 0;

//----------------------------------------------------------------------------------------------------------------------
void PhysicsRigKarmaActorData::init()
{
  ++m_actorMapRefCount;

  if (m_actorMapRefCount == 1)
  {
    NMP_ASSERT(!m_actorToMorphemeMap);
    if (!m_actorToMorphemeMap)
    {
      m_actorToMorphemeMap = (ActorToPhysicsRigKarmaActorData*) 
        NMPMemoryAlloc(sizeof(ActorToPhysicsRigKarmaActorData));
      NMP_ASSERT(m_actorToMorphemeMap);
      new(m_actorToMorphemeMap) ActorToPhysicsRigKarmaActorData(32);
    }
  }
}

//----------------------------------------------------------------------------------------------------------------------
void PhysicsRigKarmaActorData::term()
{
  --m_actorMapRefCount;

  if (m_actorMapRefCount == 0)
  {
    if (m_actorToMorphemeMap)
    {
      m_actorToMorphemeMap->~ActorToPhysicsRigKarmaActorData();
      NMP::Memory::memFree(m_actorToMorphemeMap);
      m_actorToMorphemeMap = 0;
    }
  }
}

//----------------------------------------------------------------------------------------------------------------------
PhysicsRigKarmaActorData *PhysicsRigKarmaActorData::create(physx::PxActor *actor, 
                                                             PhysicsRig::Part *owningRigPart,
                                                             PhysicsRig *owningRig)
{
  PhysicsRigKarmaActorData *data = 
    (PhysicsRigKarmaActorData*) NMPMemoryAlloc(sizeof(PhysicsRigKarmaActorData));
  NMP_ASSERT(data);
  new(data) PhysicsRigKarmaActorData(actor, owningRigPart, owningRig);
  return data;
}

//----------------------------------------------------------------------------------------------------------------------
void PhysicsRigKarmaActorData::destroy(PhysicsRigKarmaActorData *data, physx::PxActor *actor)
{
  if (!data)
  {
    return;
  }
  if (actor)
  {
    PhysicsRigKarmaActorData* element = 0;
    m_actorToMorphemeMap->find(actor, &element);
    NMP_ASSERT(m_actorToMorphemeMap->getNumUsedSlots()>0);
    NMP_ASSERT(element == data);
    m_actorToMorphemeMap->erase(actor);
  }
  NMP::Memory::memFree(data);
}

//----------------------------------------------------------------------------------------------------------------------
PhysicsRigKarmaActorData::PhysicsRigKarmaActorData(
  physx::PxActor *actor, 
  PhysicsRig::Part *owningRigPart,
  PhysicsRig *owningRig) 
  : m_owningRigPart(owningRigPart), m_owningRig(owningRig), m_userData(0) 
{
  NMP_ASSERT(getFromActor(actor) == 0);
  m_actorToMorphemeMap->insert(actor, this); // ensures it definitely goes in, even if the old value exists!
}

//----------------------------------------------------------------------------------------------------------------------
PhysicsRigKarmaActorData *PhysicsRigKarmaActorData::getFromActor(physx::PxActor *actor)
{
  PhysicsRigKarmaActorData* data = NULL;
  m_actorToMorphemeMap->find(actor, &data);
  return data;
}

} // namespace MR
//----------------------------------------------------------------------------------------------------------------------
