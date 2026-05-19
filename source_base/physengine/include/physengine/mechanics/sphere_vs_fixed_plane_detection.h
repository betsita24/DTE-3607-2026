#ifndef DTE3607_PHYSENGINE_MECHANICS_SPHERE_VS_FIXED_PLANE_DETECTION_H
#define DTE3607_PHYSENGINE_MECHANICS_SPHERE_VS_FIXED_PLANE_DETECTION_H

#include "../bits/types.h"
#include "../utils/type_conversion.h"
#include "../mechanics/compute_trajectory.h"
// stl
#include <optional>
#include <iostream>
namespace dte3607::physengine::mechanics
{

  inline std::optional<types::HighResolutionTP> detectCollisionSphereFixedPlane(
    [[maybe_unused]] types::HighResolutionTP const& sphere_tc,
    [[maybe_unused]] types::Point3 const&           sphere_p,
    [[maybe_unused]] types::ValueType               sphere_r,
    [[maybe_unused]] types::Vector3 const&          sphere_v,
    [[maybe_unused]] types::Point3 const&           fplane_q,
    [[maybe_unused]] types::Vector3 const&          fplane_n,
    [[maybe_unused]] types::Vector3 const&          external_forces,
    [[maybe_unused]] types::HighResolutionTP const& t_0,
    [[maybe_unused]] types::Duration                timestep)
  {
    // The dot product measures how much two vectors point in the same direction.
    // Positive: Vectors point mostly in the same direction.
    // Zero: Vectors are perpendicular. (parallel to the plane)
    // Negative: Vectors point opposite directions.
    auto const eps=std::numeric_limits<types::ValueType>::epsilon();
    auto r_t=timestep-(sphere_tc-t_0);

    auto ds=computeLinearTrajectory(sphere_v,external_forces,r_t).first;
    auto n=blaze::normalize(fplane_n);
    auto R=blaze::dot(ds,n);
    auto d=(fplane_q+sphere_r*n)-sphere_p;
    auto Q=blaze::dot(d,n);

    if(std::abs(R)<eps) return std::nullopt;
    //if(std::abs(Q)<eps) return std::nullopt;;
    auto x=Q/R; //xE(0,1
    if(x<=0 || x>1) return std::nullopt;

    auto ct=sphere_tc+utils::toDuration(x*r_t);
    return ct;
  }
}   // namespace dte3607::physengine::mechanics



#endif   // DTE3607_PHYSENGINE_MECHANICS_SPHERE_VS_FIXED_PLANE_DETECTION_H
