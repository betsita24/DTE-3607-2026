#ifndef DTE3607_PHYSENGINE_SOLVER_DEVELOPMENT_LEVEL1_H
#define DTE3607_PHYSENGINE_SOLVER_DEVELOPMENT_LEVEL1_H

#include "../bits/types.h"
#include "../bits/concepts.h"
#include "../utils/type_conversion.h"
#include <iostream>
#include "../mechanics/compute_trajectory.h"
namespace dte3607::physengine::solver_dev::level1
{
  using namespace types;
  struct Params{
    Vector3 F;
    Duration dt;
  };
  struct CacheProcDataBlock{
    Vector3 in_p;
    Vector3 in_v;
    Vector3 out_ds;
  };
  using CacheProcData=std::vector<CacheProcDataBlock>;
  struct SimProcDataBlock{
    Vector3 in_p;
    Vector3 in_ds;
    Vector3 out_p;
  };
  using SimProcData=std::vector<SimProcDataBlock>;
  void computeCache(CacheProcData& data,const Params& params){
    auto const proc_kernel=[&params](auto& data){
      auto [F,dt]=params;
      auto& [in_p,in_v,out_ds]=data;
      out_ds=mechanics::computeLinearTrajectory(in_v,F,dt).first;
    };
    std::ranges::for_each(data,proc_kernel);
  }
  void computeSimulation(SimProcData& data)
  {
    auto const proc_kernel=[](auto& data){
      auto& [in_p,in_ds,out_p]=data;
      out_p=in_p+in_ds;
    };
    std::ranges::for_each(data,proc_kernel);
  }
  template <concepts::SolverFixtureLevel1 Fixture_T>
  void solve([[maybe_unused]] Fixture_T&         scenario,
             [[maybe_unused]] types::NanoSeconds timestep)
  {
    Params params;
    params.F=scenario.externalForces();
    params.dt=timestep;
    auto no_rbs=scenario.noRigidBodies();
    CacheProcData cacheData;
    for(auto rid=0;rid<no_rbs;rid++){
      auto in_p=scenario.globalFramePosition(rid);
      auto in_v=scenario.getVelocity(rid);
      cacheData.push_back({in_p,in_v,{}});
    }
    computeCache(cacheData,params);
    SimProcData simData;
    for(auto rid=0;rid<no_rbs;rid++){
      simData.push_back(
        {cacheData[rid].in_p,cacheData[rid].out_ds,{}}
        );

    }
    computeSimulation(simData);
    for(auto rid=0;rid<no_rbs;rid++){
      auto p=simData[rid].out_p;
      scenario.setPosition(rid,p);
    }
  }


}   // namespace dte3607::physengine::solver_dev::level1


#endif // DTE3607_PHYSENGINE_SOLVER_DEVELOPMENT_LEVEL1_H
