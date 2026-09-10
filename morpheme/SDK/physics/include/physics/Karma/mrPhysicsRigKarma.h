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
#ifndef MR_PHYSICS_RIG_KARMA_H
#define MR_PHYSICS_RIG_KARMA_H
//----------------------------------------------------------------------------------------------------------------------
#include "physics/mrPhysicsRig.h"
#include "mrKarma.h"
#if defined(MR_OUTPUT_DEBUGGING)
#include "sharedDefines/mPhysicsDebugInterface.h"
#endif // MR_OUTPUT_DEBUGGING
#ifdef NM_COMPILER_MSVC
  #pragma warning(disable: 4555)
#endif //NM_COMPILER_MSVC
#include "NMPlatform/NMHashMap.h"
//----------------------------------------------------------------------------------------------------------------------

namespace MR
{

class PhysicsSceneKarma;

//----------------------------------------------------------------------------------------------------------------------
bool locatePhysicsRigDefKarma(uint32_t assetType, void* assetMemory);

//----------------------------------------------------------------------------------------------------------------------
/// \class MR::PhysicsRigKarma
/// \brief Base class for the Karma implementation of a physics rig
//----------------------------------------------------------------------------------------------------------------------
class PhysicsRigKarma : public PhysicsRig
{
protected:
  /// The maximum number of shapes that will appear in a physics volume. Used to size temporary
  /// internal memory.
  enum { MAX_SHAPES_IN_VOLUME = 16 }; 
public:

  class PartKarma : public Part
  {
    friend class PhysicsRigKarma;

  public:
    PartKarma();

    /// The underlying Karma rigid body (not the kinematic object if the rig is articulation).
    MdtBodyID getRigidBody() { return m_rigidBody; }
    const MdtBodyID getRigidBody() const {return m_rigidBody;}

    void addVelocityChange(const NMP::Vector3& velChange, const NMP::Vector3& worldPos, float angularMultiplier = 1.0f) NM_OVERRIDE;
    void addImpulse(const NMP::Vector3 &impulse) NM_OVERRIDE;
    void addTorqueImpulse(const NMP::Vector3& torqueImpulse) NM_OVERRIDE;
    void addTorque(const NMP::Vector3& torque) NM_OVERRIDE;
    void addForce(const NMP::Vector3 &force) NM_OVERRIDE;
    void addLinearVelocityChange(const NMP::Vector3& velChange) NM_OVERRIDE;
    void addAngularAcceleration(const NMP::Vector3& angularAcceleration) NM_OVERRIDE;

    float getSKDeviation() const NM_OVERRIDE;
    float getSKDeviationAngle() const NM_OVERRIDE;

  protected:
    MdtBodyID m_rigidBody;
    /// Current increase in the skin width (contactOffset) above the value that was authoured. Used
    /// to prevent unnecessary calls to change the skin width
    float m_currentSkinWidthIncrease; 

    float   m_SKDeviation; ///< If SK, then this is the current position deviation from the target.
    float   m_SKDeviationAngle; ///< If SK then this is the current orientation deviation (in radians) from the target.
  };

  class JointKarma : public Joint
  {
  public:

    JointKarma(const PhysicsSixDOFJointDef* const def);

    PhysicsSixDOFJointModifiableLimits&       getModifiableLimits()       { return m_modifiableLimits; }
    const PhysicsSixDOFJointModifiableLimits& getModifiableLimits() const { return m_modifiableLimits; }

    void clampToLimits(NMP::Quat& orientation, float limitFrac, const NMP::Quat* origQ) const NM_OVERRIDE;
    void expandLimits(const NMP::Quat& orientation) NM_OVERRIDE;
    void scaleLimits(float scaleFactor) NM_OVERRIDE;
    void resetLimits() NM_OVERRIDE;

#if defined(MR_OUTPUT_DEBUGGING)
    virtual uint32_t serializeTxFrameData(void* outputBuffer, uint32_t outputBufferSize) const NM_OVERRIDE;
    void updateSerializeTxFrameData();
#endif // MR_OUTPUT_DEBUGGING

  protected:
#if defined(MR_OUTPUT_DEBUGGING)
    PhysicsSixDOFJointFrameData   m_serializeTxFrameData; // Copy of data to be serialized for debug render.
#endif // MR_OUTPUT_DEBUGGING

    PhysicsSixDOFJointModifiableLimits m_modifiableLimits; // Copy of joint limits that can be modified at runtime.
    const PhysicsSixDOFJointDef*    m_def;    // Pointer to jointDef (owned by parent rig).
  };


  //--------------------------------------------------------------------------------------------------------------------
  /// Initialises rig ID and the type
  static void init(PhysicsRigKarma* physicsRigKarma);

  /// Will return a pointer only if this is of type TYPE_ARTICULATED
  class PhysicsRigKarmaArticulation* getPhysicsRigKarmaArticulation();

  /// Returns the unique identified for this rig
  int32_t getRigID() const { return m_rigID; }

  void setKinematicPos(const NMP::Vector3& pos) NM_OVERRIDE;

  float getMaxSKDeviation() const NM_OVERRIDE;

  void requestJointProjectionParameters(int iterations, float linearTolerance, float angularTolerance) NM_OVERRIDE;

  /// Application should pass in any actor being used for capsule/character movement
  void setCharacterControllerActor(physx::PxRigidActor* characterControllerActor) { 
    m_characterControllerActor = characterControllerActor; }

  /// Returns the PhysX actor used by the Character Controller associated with this physics rig.
  physx::PxRigidActor* getCharacterControllerActor() { return m_characterControllerActor; }
  const physx::PxRigidActor* getCharacterControllerActor() const { return m_characterControllerActor; }

  /// Get the Karma specific scene.
  PhysicsSceneKarma* getPhysicsScenePhysX() const { return (PhysicsScenePhysX3*)m_physicsScene; };

  /// \name Gets the PhysX3 specific part given the part index
  /// @{
  PartKarma* getPartKarma(uint32_t partIndex);
  const PartKarma* getPartKarma(uint32_t partIndex) const;
  /// @}

  void receiveImpulse(
    int32_t inputPartIndex,
    const NMP::Vector3& position,
    const NMP::Vector3& direction,
    float localMagnitude,
    float localAngularMultiplier,
    float localResponseRatio,
    float fullBodyMagnitude,
    float fullBodyAngularMultiplier,
    float fullBodyLinearMultiplier,
    float fullBodyResponseRatio,
    bool positionInWorldSpace,
    bool directionInWorldSpace,
    bool applyAsVelocityChange) NM_OVERRIDE;

  void receiveTorqueImpulse(
    int32_t inputPartIndex,
    const NMP::Vector3& direction,
    float localMagnitude,
    float localResponseRatio,
    float fullBodyMagnitude,
    float fullBodyResponseRatio,
    bool directionInWorldSpace,
    bool applyAsVelocityChange);

  virtual void setSkinWidthIncrease(uint32_t partIndex, float skinWidthIncrease) NM_OVERRIDE;

  void scaleFrictionOnPart(const int32_t partIndex, const float frictionScale) NM_OVERRIDE;

  /// This should get called each update by morpheme nodes (or possibly anything else) to inform the
  /// rig that a physical joint has been created, or is being actively maintained, on the rig. If
  /// the rig gets an update and the joint hasn't been deregistered, then the joint will be
  /// released. This allows operator nodes to create joints that will be released when the operator
  /// stops being active.
  void registerJointOnRig(physx::PxD6Joint* joint);
  /// Should be called when a joint has been released.
  void deRegisterJointOnRig(physx::PxD6Joint* joint);

protected:
  /// This should be called internally in the pre-physics update
  void updateRegisteredJoints();

  /// Position we move the actors to when we disable the body (and make it kinematic)
  NMP::Matrix34 m_kinematicPose;

  /// \brief Fills the PxMaterialDesc with the PhysicsRigDef::Part::Material object.
  static physx::PxMaterial* createMaterial(const PhysicsRigDef::Part::Material& material);

  /// Array of pointers to the materials used by each part. 
  physx::PxMaterial**  m_materials;

  /// The desired (in this frame) iterations for resolving joint separation. Will be reset after the physics step.
  int m_desiredJointProjectionIterations;
  /// The desired (in this frame) distance tolerance for resolving joint separation. Will be reset after the physics step.
  float m_desiredJointProjectionLinearTolerance;
  /// The desired (in this frame) angular tolerance for resolving joint separation. Will be reset after the physics step.
  float m_desiredJointProjectionAngularTolerance;

private:

  /// Used to keep track of which rig instance is which, e.g. so you can detect a different
  /// character's collision but ignore your own
  int32_t m_rigID; 

  /// the actor being used for character control
  physx::PxRigidActor*  m_characterControllerActor;

  typedef NMP::hash_map<physx::PxD6Joint*, bool> RegisteredJoints;
  RegisteredJoints m_registeredJoints;
};

//----------------------------------------------------------------------------------------------------------------------
struct PhysicsRigKarmaBodyData
{
  static void init();
  static void term();

  static PhysicsRigKarmaBodyData *create(
    MdtBodyID body, 
    PhysicsRig::Part* owningRigPart,
    PhysicsRig* owningRig);
  static void destroy(PhysicsRigKarmaBodyData *data, MdtBodyID body);
  PhysicsRigKarmaBodyData(MdtBodyID body, PhysicsRig::Part* owningRigPart, PhysicsRig* owningRig);
  /// More application-specific user data structures will have a function like this - so mirror their API
  static PhysicsRigKarmaBodyData *getFromActor(MdtBodyID body);

  /// If non-zero, this will point to the physics rig part associated with this actor/shape etc
  PhysicsRig::Part* m_owningRigPart;
  /// If non-zero, this will point to the physics rig associated with this actor/shape etc
  PhysicsRig* m_owningRig;

  /// For application use
  void *m_userData;

  typedef NMP::hash_map<MdtBodyID, PhysicsRigKarmaBodyData*> BodyToPhysicsRigKarmaBodyData;

private:
  static BodyToPhysicsRigKarmaBodyData* m_bodyToMorphemeMap;
  static uint32_t m_bodyMapRefCount;
};

} // namespace MR

//----------------------------------------------------------------------------------------------------------------------
#endif // MR_PHYSICS_RIG_KARMA_H
//----------------------------------------------------------------------------------------------------------------------
