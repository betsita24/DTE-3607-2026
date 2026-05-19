#ifndef DTE3607_PHYSENGINE_MECHANICS_SPHERE_VS_SPHERE_DETECTION_H
#define DTE3607_PHYSENGINE_MECHANICS_SPHERE_VS_SPHERE_DETECTION_H

#include "compute_trajectory.h"
#include "../bits/types.h"
#include "../utils/type_conversion.h"
// stl
#include <optional>
#include <cmath>
#include <limits>

namespace dte3607::physengine::mechanics
{

  inline std::optional<types::HighResolutionTP> detectCollisionSphereSphere(
    [[maybe_unused]] types::HighResolutionTP const& s1_tc,
    [[maybe_unused]] types::Point3 const&           s1_p,
    [[maybe_unused]] types::ValueType               s1_r,
    [[maybe_unused]] types::Vector3 const&          s1_v,
    [[maybe_unused]] types::HighResolutionTP const& s2_tc,
    [[maybe_unused]] types::Point3 const&           s2_p,
    [[maybe_unused]] types::ValueType               s2_r,
    [[maybe_unused]] types::Vector3 const&          s2_v,
    [[maybe_unused]] types::Vector3 const&          external_forces,
    [[maybe_unused]] types::HighResolutionTP const& t_0,
    [[maybe_unused]] types::Duration                timestep)
  {
    auto eps=std::numeric_limits<types::ValueType>::epsilon();
    auto tc=std::max(s1_tc,s2_tc);
    auto r_t=timestep-(tc-t_0);

    auto ds1=computeLinearTrajectory(s1_v,external_forces,r_t).first;
    auto ds2=computeLinearTrajectory(s2_v,external_forces,r_t).first;

    auto Q=s2_p-s1_p;
    auto R=ds2-ds1;

    auto r=s1_r+s2_r;

    auto QR=blaze::dot(Q,R);
    auto QQ=blaze::dot(Q,Q);
    auto RR=blaze::dot(R,R);

    auto y=(QR*QR)-(RR*(QQ-(r*r)));

    if (QQ-(r*r) < eps) return tc;
    if (RR < eps) return std::nullopt;
    if(y < 0) return std::nullopt;

    auto num=-QR-std::sqrt(y);
    auto x=num/RR;
    if(x<=0 || x>1) return std::nullopt;

    auto ct=tc+utils::toDuration(x*r_t);
    return ct;

  }

}   // namespace dte3607::physengine::mechanics



#endif   // DTE3607_PHYSENGINE_MECHANICS_SPHERE_VS_SPHERE_DETECTION_H
