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
#ifndef MR_KARMA_H
#define MR_KARMA_H

// Define this to enable attempted recovery from PhysX making the character explode. Simply resets
// the parts to the origin! Just do it on PC so consoles remain uncluttered for profiling.
#if defined(NM_HOST_WIN32) || defined(NM_HOST_WIN64)
  #define RECOVER_FROM_ERRORS
#endif

#include "NMPlatform/NMPlatform.h"
#include "NMPlatform/NMVector3.h"
#include "NMPlatform/NMMatrix34.h"
#include "NMPlatform/NMQuat.h"

#include <Mst/Mst.h>
#include <MeGlobals/MeMath.h>


namespace MR
{

    //MeQuaternions are wxyz

//----------------------------------------------------------------------------------------------------------------------
static inline void nmVector3ToMeVector3(const NMP::Vector3& vin, MeVector3& vout)
{
    MeVector3Copy(vout, vin.getPtr());
}

//----------------------------------------------------------------------------------------------------------------------
static inline NMP::Vector3 nmMeVector3ToVector3(const MeVector3& v)
{
  return NMP::Vector3(v[0], v[1], v[2]);
}

//----------------------------------------------------------------------------------------------------------------------
static inline void nmQuatToMeQuaternion(const NMP::Quat& qin, MeVector4& qout)
{
    MeQuaternionSet(qout, qin.w, qin.x, qin.y, qin.z);
}

//----------------------------------------------------------------------------------------------------------------------
static inline NMP::Quat nmMeQuaternionToQuat(const MeVector4& q)
{
    return NMP::Quat(q[1], q[2], q[3], q[0]);
}
//----------------------------------------------------------------------------------------------------------------------
static inline NMP::Matrix34 nmMeMatrix4ToNmMatrix34(const MeMatrix4& tm)
{
  MeVector4 meq;
  MeVector3 mep;
  NMP::Quat quat;
  NMP::Matrix34 m;

  MeQuaternionFromTM(meq, tm);

  quat = nmMeQuaternionToQuat(meq);
  m.fromQuat(quat);
  m.translation().set(tm[3][0], tm[3][1], tm[3][2]);
  return m;
}
//----------------------------------------------------------------------------------------------------------------------
static inline void nmMatrix34ToMeMatrix4(const NMP::Matrix34& min, MeMatrix4& mout)
{
  MeVector4 meq;
  NMP::Quat quat = min.toQuat();
  NMP::Vector3 pos = min.translation();

  nmQuatToMeQuaternion(quat, meq);

  MeMatrix4TMSetRotationFromQuaternion(mout, meq);
  MeMatrix4TMSetPosition(mout, pos.x, pos.y, pos.z);
}

//----------------------------------------------------------------------------------------------------------------------
static inline void getBodyTransform(const MdtBodyID& body, MeMatrix4& mout)
{
  MdtBodyGetTransform(body, mout);
}

//----------------------------------------------------------------------------------------------------------------------
static inline void getCOMGlobalPose(const MdtBodyID& body, MeMatrix4& mout)
{
  MeMatrix4Ptr ptr = MdtBodyGetCenterOfMassTransformPtr(body);
  MeMatrix4Copy(ptr, mout);
}

//----------------------------------------------------------------------------------------------------------------------
static inline void getLinearVelocity(const MdtBodyID& body, MeVector3& vout)
{
  MdtBodyGetLinearVelocity(body, vout);
}

//----------------------------------------------------------------------------------------------------------------------
static inline void getAngularVelocity(const MdtBodyID& body, MeVector3& vout)
{
  MdtBodyGetAngularVelocity(body, vout);
}

//----------------------------------------------------------------------------------------------------------------------
static inline void getPointVelocity(const MdtBodyID& body, MeVector3& point)
{
  MeVector3 rpoint, compos, velocity, angvel, temp;
  MdtBodyGetCenterOfMassPosition(body, compos);
  MeVector3Subtract(rpoint, point, compos);

  getLinearVelocity(body, velocity);
  getAngularVelocity(body, angvel);
  MeVector3Cross(temp, angvel, rpoint);
  MeVector3Add(point, velocity, temp);
}

}

//----------------------------------------------------------------------------------------------------------------------
#endif // MR_PHYSX_H
//----------------------------------------------------------------------------------------------------------------------
