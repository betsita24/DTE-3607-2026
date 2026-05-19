#ifndef DTE3607_PHYSENGINE_MECHANICS_SPHERE_VS_SPHERE_RESPONSE_H
#define DTE3607_PHYSENGINE_MECHANICS_SPHERE_VS_SPHERE_RESPONSE_H

#include "../bits/types.h"

// stl
#include <utility>

namespace dte3607::physengine::mechanics
{

  inline
    std::pair<types::Vector3, types::Vector3>
    computeImpactResponseSphereSphere(
      [[maybe_unused]] types::Point3 const&  s1_p,
      [[maybe_unused]] types::Vector3 const& s1_v,
      [[maybe_unused]] types::ValueType      s1_mass,
      [[maybe_unused]] types::Point3 const&  s2_p,
      [[maybe_unused]] types::Vector3 const& s2_v,
      [[maybe_unused]] types::ValueType      s2_mass)
  {
    auto d=(s2_p-s1_p)/blaze::dot((s2_p-s1_p),(s2_p-s1_p));

    auto v1d=blaze::dot(s1_v,d);
    auto v2d=blaze::dot(s2_v,d);

    auto v1n=s1_v-v1d*d;
    auto v2n=s2_v-v2d*d;

    auto v1dp=((s1_mass-s2_mass)*v1d)/(s1_mass+s2_mass)+(2*s2_mass*v2d)/(s1_mass+s2_mass);
    auto v2dp=((s2_mass-s1_mass)*v2d)/(s1_mass+s2_mass)+(2*s1_mass*v1d)/(s1_mass+s2_mass);

    auto v1p=v1n+v1dp*d;
    auto v2p=v2n+v2dp*d;

    return {v1p,v2p};
  }


}   // namespace dte3607::physengine::mechanics


#endif   // DTE3607_PHYSENGINE_MECHANICS_SPHERE_VS_SPHERE_RESPONSE_H
