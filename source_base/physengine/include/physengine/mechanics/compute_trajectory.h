#ifndef DTE3607_PHYSENGINE_MECHANICS_COMPUTE_TRAJECTORY_H
#define DTE3607_PHYSENGINE_MECHANICS_COMPUTE_TRAJECTORY_H


#include "../bits/types.h"
#include "../utils/type_conversion.h"
namespace dte3607::physengine::mechanics
{

  inline std::pair<types::Vector3, types::Vector3> computeLinearTrajectory(
    [[maybe_unused]] types::Vector3 const& velocity,
    [[maybe_unused]] types::Vector3 const& external_forces,
    [[maybe_unused]] types::Duration       timestep)
  {
    auto dt_scalar=utils::toDtScalar(timestep);
    //s=vt+0.5at2
    //a=F/m m=1
    auto a=external_forces*dt_scalar;
    auto linear_traj=velocity*dt_scalar+0.5*a*dt_scalar;
    return {linear_traj,a};
  }


}   // namespace dte3607::physengine::mechanics

#endif // DTE3607_PHYSENGINE_MECHANICS_COMPUTE_TRAJECTORY_H
