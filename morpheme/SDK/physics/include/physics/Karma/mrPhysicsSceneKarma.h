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
#ifdef _MSC_VER
  #pragma once
#endif
#ifndef MR_PHYSICS_SCENE_KARMA_H
#define MR_PHYSICS_SCENE_KARMA_H
//----------------------------------------------------------------------------------------------------------------------
#include "NMPlatform/NMPlatform.h"
#include "NMPlatform/NMVector3.h"
#include "NMPlatform/NMMatrix34.h"
#include "NMPlatform/NMQuat.h"
#include "NMPlatform/NMHashMap.h"
#include "physics/mrPhysicsScene.h"
#include "physics/Karma/mrKarma.h"
//----------------------------------------------------------------------------------------------------------------------

namespace MR
{

/// user data attached to Karma bodies etc must be of this type - see the mrPhysicsRigKarma.h for the declaration.
struct PhysicsRigKarmaBodyData;

class CharacterControllerInterface;
struct PhysicsSerialisationBuffer;
class PhysicsRigKarma;

//----------------------------------------------------------------------------------------------------------------------
/// \class PhysicsSceneKarma
///
/// Interface used to access the physics scene by morpheme runtime.
//----------------------------------------------------------------------------------------------------------------------
class PhysicsSceneKarma : public PhysicsScene
{
public:
  //----------------------------------------------------------------------
  // Functions that the application should call at the appropriate times
  //----------------------------------------------------------------------
  PhysicsSceneKarma(MdtWorldID karmaScene = 0);

  virtual ~PhysicsSceneKarma();

  /// Allow setting the Karma scene in case it's not possible to pass it in in the constructor
  void setKarmaScene(MdtWorldID karmaScene);

  //----------------------------------------------------------------------
  // Functions that the application implement unless the default implementation is OK
  //----------------------------------------------------------------------

  /// Cast a ray. Returns true/false to indicate a hit, and if there is a hit then hitDist etc will
  /// be set (hit Velocity is the velocity of the point on the object hit). Can pass in objects to
  /// ignore.
  bool castRay(
    const NMP::Vector3&                 start,
    const NMP::Vector3&                 delta,
    const PhysicsRig*                   skipChar,
    const CharacterControllerInterface* skipCharController,
    float&                              hitDist,
    NMP::Vector3&                       hitPosition,
    NMP::Vector3&                       hitNormal,
    NMP::Vector3&                       hitVelocity) const NM_OVERRIDE;

  /// This will return the floor position below pos.
  /// Default implementation simply ray casts. The application may wish to improve on this.
  /// skipChar indicates the character that needs to be skipped form the tests
  NMP::Vector3 getFloorPositionBelow(
    const NMP::Vector3& pos,
    const PhysicsRig*   skipChar,
    float               distToCheck) const NM_OVERRIDE;

  /// Returns the gravity in the physics simulation.
  /// Default implementation returns the Karma scene gravity
  NMP::Vector3 getGravity() NM_OVERRIDE;

  /// Sets the gravity used in the physics simulation
  /// Default implementation sets the Karma scene gravity
  void setGravity(const NMP::Vector3& gravity) NM_OVERRIDE;

  /// Collides a ray against the environment. Returns true if there was a hit, and fills in
  /// raycastHit.
  virtual bool rayCollide(
    physx::PxRaycastHit& raycastHit,
    const NMP::Vector3&  position, 
    const NMP::Vector3&  direction, 
    float                distance, 
    uint32_t             collisionIgnoreMask) const;

public:
  //----------------------------------------------------------------------
  // Functions below here are primarily for use of the morpheme runtime
  //----------------------------------------------------------------------

  /// Allow access to the Karma scene for situations where it's really awkward to avoid it.
  MdtWorldID getKarmaScene() { return m_karmaScene; };
  const MdtWorldID getKarmaScene() const { return m_karmaScene; };

private:
  MdtWorldID m_karmaScene;

#ifdef NM_HOST_64_BIT
  uint32_t pad[2];
#endif // NM_HOST_64_BIT

};


#define INITIAL_SHAPEMAP_SIZE 256
//----------------------------------------------------------------------------------------------------------------------
/// \struct KarmaPerBodyData
///
/// Per-body data that is needed on physics objects if Euphoria is being used
//----------------------------------------------------------------------------------------------------------------------
struct KarmaPerBodyData
{
  static void initialiseMap()
  {
    NMP_ASSERT_MSG(s_mapAllocator == NULL && s_bodyToDataMap == NULL, "KarmaPerBodyData map already initialised.");

    NMP::Memory::Resource resource = NMPMemoryAllocateFromFormat(NMP::HeapAllocator::getMemoryRequirements());
    s_mapAllocator = NMP::HeapAllocator::init(resource);

    NMP::Memory::Format mapFormat(sizeof(BodyToDataMap));
    NMP::Memory::Resource mapResource = NMPMemoryAllocateFromFormat(mapFormat);
    s_bodyToDataMap = BodyToDataMap::init(mapResource, INITIAL_SHAPEMAP_SIZE, s_mapAllocator);
    NMP_ASSERT(mapResource.format.size == 0);
  }

  static void destroyMap()
  {
    if (s_bodyToDataMap)
    {
      s_bodyToDataMap->~BodyToDataMap();
      NMP::Memory::memFree(s_bodyToDataMap);
      s_bodyToDataMap = NULL;
    }

    if (s_mapAllocator)
    {
      s_mapAllocator->term();
      s_mapAllocator->~HeapAllocator();
      NMP::Memory::memFree(s_mapAllocator);
      s_mapAllocator = NULL;
    }
  }

  static KarmaPerBodyData* create(MdtBodyID body)
  {
    if (!s_bodyToDataMap)
      return 0;
    KarmaPerBodyData* data = (KarmaPerBodyData*) NMPMemoryAlloc(sizeof(KarmaPerBodyData));
    NMP_ASSERT(data);
    new (data) KarmaPerBodyData(body);
    return data;
  }

  static void destroy(KarmaPerBodyData* data, MdtBodyID body)
  {
    if (!s_bodyToDataMap)
      return;
    if (!data)
      return;
    if (body)
    {
      s_bodyToDataMap->erase(body);
    }
    NMP::Memory::memFree(data);
  }

  static KarmaPerBodyData* getFromBody(MdtBodyID body)
  {
    if (!s_bodyToDataMap)
      return 0;
    KarmaPerBodyData* pVal = 0;
    s_bodyToDataMap->find(body, &pVal);
    return pVal;
  }

  // Data
#if defined(MR_OUTPUT_DEBUGGING)
  NMP::Vector3 m_debugColour;
#endif
  int32_t m_dataIndex; // Index into the array of EA objects

private:
  typedef NMP::hash_map<MdtBodyID, KarmaPerBodyData*>  BodyToDataMap;

  KarmaPerBodyData(MdtBodyID body) : m_dataIndex(0)
  {
    NMP_ASSERT(getFromBody(body) == 0);
    s_bodyToDataMap->insert(body, this);
#if defined(MR_OUTPUT_DEBUGGING)
    m_debugColour.setToZero();
#endif
  }

  static BodyToDataMap*      s_bodyToDataMap;
  static NMP::HeapAllocator*  s_mapAllocator;
};


/// returns the body tm
void getBodyGlobalPoseTM(const MdtBodyID body, NMP::Matrix34& bodyToWorld);
// sets the body TM - This method instantaneously changes the body space to world space transformation.
void setBodyGlobalPoseTM(MdtBodyID body, const NMP::Matrix34& bodyToWorld);
/// applies an impulse to the point on the body: impulse and position coordinates are relative and wrt global frame
void addImpulseToBody(MdtBodyID body, const NMP::Vector3 &impulse, const NMP::Vector3 &position, float torqueMultiplier = 1.0f);
/// applies an impulse to the point on the body: impulse and position coordinates are relative and wrt body frame
void addLocalImpulseAtLocalPosToBody(MdtBodyID body, const NMP::Vector3 &impulse, const NMP::Vector3 &position, float torqueMultiplier = 1.0f);
/// applies a force to the point on the body: force and position coordinates are wrt global frame
void addForceToBody(MdtBodyID body, const NMP::Vector3 &force, const NMP::Vector3 &position);
/// applies a force to the body: force and is in the global frame
void addForceToBody(MdtBodyID body, const NMP::Vector3 &force);
/// applies pure linear impulse (i.e. as if to body centre of mass): impulse coordinates wrt global frame
void addImpulseToBody(MdtBodyID body, const NMP::Vector3& impulse);
/// applies a pure torque (i.e. as if via a couple): torque coordinates wrt global frame
void addTorqueToBody(MdtBodyID body, const NMP::Vector3& torque);
/// applies a pure torqueImpulse (i.e. as if via a couple): torqueImpulse coordinates wrt global frame
void addTorqueImpulseToBody(MdtBodyID body, const NMP::Vector3& torqueImpulse);

/// applies an acceleration to the body - accel is in the global frame
void addAccelerationToBody(MdtBodyID body, const NMP::Vector3 &accel);

/// Applies a velocity change at the world space point, with an optional multiplier for the angular amount
void addVelocityChangeToBody(MdtBodyID body, const NMP::Vector3& velChange, const NMP::Vector3& worldPos, float angularMultiplier = 1.0f);
/// Applies a linear velocity change
void addLinearVelocityChangeToBody(MdtBodyID body, const NMP::Vector3& velChange);
/// Applies an angular velocity change
void addAngularVelocityChangeToBody(MdtBodyID body, const NMP::Vector3& angularVelChange);
/// Applies an angular acceleration
void addAngularAccelerationToBody(MdtBodyID body, const NMP::Vector3& angularAccel);

/// aux used to convert position from actorlocal to world frame
void bodyToWorldPoint(const MdtBodyID body, const NMP::Vector3& xLocal, NMP::Vector3& xWorld);
/// aux used to convert normal from actorlocal to world frame
void bodyToWorldNormal(const MdtBodyID body, const NMP::Vector3& nLocal, NMP::Vector3& nWorld);
/// aux to convert actor local direction and point of application eg. of an impulse
void bodyToWorldImpulse(MdtBodyID body, const NMP::Vector3 &dirL, const NMP::Vector3 &posL, NMP::Vector3 &dirW, NMP::Vector3 &posW);
// aux used to convert normal from world to actorlocal frame
void worldToBodyNormal(const MdtBodyID body, const NMP::Vector3& nWorld, NMP::Vector3& nLocal);
// aux used to convert position from world to actorlocal frame
void worldToBodyPoint(const MdtBodyID body, const NMP::Vector3& xWorld, NMP::Vector3& xLocal);

/// returns the mass frame of the body
NMP::Matrix34 getBodyCOMTM(const MdtBodyID body);
/// returns the centre of mass position of the body
NMP::Vector3 getBodyCOMPos(const MdtBodyID body);
/// returns the angular velocity of the body
NMP::Vector3 getBodyAngVelW(const MdtBodyID body);
/// returns the linear velocity of the body
NMP::Vector3 getBodyLinVelW(const MdtBodyID body);
/// returns world frame actor inertia matrix
NMP::Matrix34 getBodyInertiaWorld(const MdtBodyID body);
/// returns the body mass, or 0 if it's not dynamic
float getBodyMass(const MdtBodyID body);

/// zeros the linear velocity of the body
void setBodyLinVelW(MdtBodyID body, const NMP::Vector3 &accel);
/// zeros the angular velocity of the body
void setBodyAngVelW(MdtBodyID body, const NMP::Vector3 &accel);

//----------------------------------------------------------------------------------------------------------------------
// inline functions
//----------------------------------------------------------------------------------------------------------------------
NM_INLINE void setBodyLinVelW(MdtBodyID body, const NMP::Vector3 &v)
{
  MdtBodySetLinearVelocity(body, v.x, v.y, v.z);
}
//----------------------------------------------------------------------------------------------------------------------
NM_INLINE void setBodyAngVelW(MdtBodyID body, const NMP::Vector3 &v)
{
  MdtBodySetAngularVelocity(body, v.x, v.y, v.z);
}

//----------------------------------------------------------------------------------------------------------------------
NM_INLINE NMP::Matrix34 getBodyCOMTM(const MdtBodyID body)
{
    //  MdtBodyGetCenterOfMassRelativeTransform ?
  MeMatrix4 tm;
  MeMatrix4Copy(tm, MdtBodyGetCenterOfMassTransformPtr(body));
  return MR::nmMeMatrix4ToNmMatrix34(tm);
}

//----------------------------------------------------------------------------------------------------------------------
NM_INLINE NMP::Vector3 getBodyCOMPos(const MdtBodyID body)
{
  //  MdtBodyGetCenterOfMassRelativePosition ?
  MeVector3 pos;
  MdtBodyGetCenterOfMassPosition(body, pos);
  return nmMeVector3ToVector3(pos);
}

//----------------------------------------------------------------------------------------------------------------------
NM_INLINE void getBodyGlobalPoseTM(const MdtBodyID body, NMP::Matrix34& bodyToWorld) 
{ 
    MeMatrix4 tm;
    MdtBodyGetTransform(body, tm);
    bodyToWorld = MR::nmMeMatrix4ToNmMatrix34(tm);
} 

//----------------------------------------------------------------------------------------------------------------------
NM_INLINE void setBodyGlobalPoseTM(MdtBodyID body, const NMP::Matrix34& newbodyToWorld) 
{ 
    MeMatrix4 tm;
    MR::nmMatrix34ToMeMatrix4(newbodyToWorld, tm);
    MdtBodySetTransform(body, tm);
}

//----------------------------------------------------------------------------------------------------------------------
NM_INLINE NMP::Vector3 getBodyAngVelW(const MdtBodyID body)
{
  MeVector3 angvel;
  MdtBodyGetAngularVelocity(body, angvel);
  return nmMeVector3ToVector3(angvel);
}

//----------------------------------------------------------------------------------------------------------------------
NM_INLINE NMP::Vector3 getBodyLinVelW(const MdtBodyID body)
{
    MeVector3 linvel;
    MdtBodyGetLinearVelocity(body, linvel);
    return nmMeVector3ToVector3(linvel);
}

//----------------------------------------------------------------------------------------------------------------------
NM_INLINE void addLinearVelocityChangeToBody(MdtBodyID body, const NMP::Vector3& velChange)
{
  //if (actor.is<physx::PxRigidBody>())
  //    actor.is<physx::PxRigidBody>()->addForce(nmVector3ToPxVec3(velChange), physx::PxForceMode::eVELOCITY_CHANGE);
}

//----------------------------------------------------------------------------------------------------------------------
NM_INLINE void addAngularVelocityChangeToBody(MdtBodyID body, const NMP::Vector3& angularVelChange)
{
  //if (actor.is<physx::PxRigidBody>())
  //    actor.is<physx::PxRigidBody>()->addTorque(nmVector3ToPxVec3(angularVelChange), physx::PxForceMode::eVELOCITY_CHANGE);
}

//----------------------------------------------------------------------------------------------------------------------
NM_INLINE void addAngularAccelerationToBody(MdtBodyID body, const NMP::Vector3& angularAccel)
{
  //if (actor.is<physx::PxRigidBody>())
  //    actor.is<physx::PxRigidBody>()->addTorque(nmVector3ToPxVec3(angularAccel), physx::PxForceMode::eACCELERATION);
}

//----------------------------------------------------------------------------------------------------------------------
NM_INLINE void addForceToBody(MdtBodyID body, const NMP::Vector3 &force)
{
  MdtBodyAddForce(body, force.x, force.y, force.z);
}

//----------------------------------------------------------------------------------------------------------------------
NM_INLINE void addAccelerationToBody(MdtBodyID body, const NMP::Vector3 &accel)
{
  //if (actor.is<physx::PxRigidBody>())
  //  actor.is<physx::PxRigidBody>()->addForce(nmVector3ToPxVec3(accel), physx::PxForceMode::eACCELERATION);
}

//----------------------------------------------------------------------------------------------------------------------
NM_INLINE void addImpulseToBody(MdtBodyID body, const NMP::Vector3 &impulse)
{
  MdtBodyAddImpulse(body, impulse.x, impulse.y, impulse.z);
}

//----------------------------------------------------------------------------------------------------------------------
NM_INLINE void addTorqueToBody(MdtBodyID body, const NMP::Vector3 &torque)
{
  MdtBodyAddTorque(body, torque.x, torque.y, torque.z);
}

//----------------------------------------------------------------------------------------------------------------------
NM_INLINE void addTorqueImpulseToBody(MdtBodyID body, const NMP::Vector3 &torqueImpulse)
{
  //if (actor.is<physx::PxRigidBody>())
  //  actor.is<physx::PxRigidBody>()->addTorque(nmVector3ToPxVec3(torqueImpulse), physx::PxForceMode::eIMPULSE);
}

//----------------------------------------------------------------------------------------------------------------------
NM_INLINE NMP::Vector3 PhysicsSceneKarma::getGravity() 
{
  MeVector3 g;
  MdtWorldGetGravity(m_karmaScene, g);
  return nmMeVector3ToVector3(g);
}

//----------------------------------------------------------------------------------------------------------------------
NM_INLINE float getBodyMass(const MdtBodyID body)
{
  MdtBodyGetMass(body);
}

} // namespace

//----------------------------------------------------------------------------------------------------------------------
#endif // MR_PHYSICS_SCENE_KARMA_H
//----------------------------------------------------------------------------------------------------------------------
