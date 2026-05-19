#ifndef DTE3607_PHYSENGINE_SOLVER_DEVELOPMENT_LEVEL2_H
#define DTE3607_PHYSENGINE_SOLVER_DEVELOPMENT_LEVEL2_H

#include "../bits/types.h"
#include "../bits/concepts.h"
#include "../utils/type_conversion.h"
#include "../mechanics/compute_trajectory.h"
#include "../mechanics/sphere_vs_fixed_plane_detection.h"
#include "../mechanics/sphere_vs_fixed_plane_response.h"
#include "../mechanics/sphere_vs_sphere_detection.h"
#include "../mechanics/sphere_vs_sphere_response.h"

#include <algorithm>
#include <optional>
#include <vector>
#include <unordered_set>
#include <unordered_map>

namespace dte3607::physengine::solver_dev::level2
{

  struct Params {
    types::Vector3 F;
    types::Duration dt;
  };

  struct SphereGeomDataBlock {
    size_t                  s_id;
    types::Vector3          s_p;
    types::Vector3          s_v;
    types::Vector3          s_ds;
    types::HighResolutionTP s_tc;
    types::ValueType        s_r;
  };
  using SphereGeomData = std::vector<SphereGeomDataBlock>;

  struct InfPlaneGeomDataBlock {
    size_t         p_id;
    types::Vector3 p_n;
    types::Vector3 p_q;
  };
  using InfPlaneGeomData = std::vector<InfPlaneGeomDataBlock>;

  struct IntsecStatusDataBlock {
    bool                                   is_collision;
    std::optional<types::HighResolutionTP> col_tp;
  };

  struct IntersectDetProcDataBlock {
    SphereGeomDataBlock                sphere;
    InfPlaneGeomDataBlock              plane;
    std::optional<SphereGeomDataBlock> sphere_b;
    IntsecStatusDataBlock              status;
  };
  using IntersectDetProcData = std::vector<IntersectDetProcDataBlock>;


  void computeCache(SphereGeomData& O, Params const& params)
  {
    auto const proc_kernel = [&params](auto& o) {
      auto const& [F, dt] = params;
      auto& [id, p, v, out_ds, tc, r] = o;
      out_ds = mechanics::computeLinearTrajectory(v, F, dt).first;
    };
    std::ranges::for_each(O, proc_kernel);
  }


  IntersectDetProcData detectCollisions(types::HighResolutionTP t_0,
                                        Params const&           params,
                                        SphereGeomData const&   O,
                                        InfPlaneGeomData const& F)
  {
    IntersectDetProcData C;

    for (auto const& sphere : O) {
      for (auto const& plane : F) {
        std::optional<types::HighResolutionTP> t_opt =
          mechanics::detectCollisionSphereFixedPlane(
            sphere.s_tc, sphere.s_p, sphere.s_r,
            sphere.s_v,
            plane.p_q, plane.p_n,
            params.F, t_0, params.dt);

        C.push_back({
          .sphere   = sphere,
          .plane    = plane,
          .sphere_b = std::nullopt,
          .status   = {
              .is_collision = static_cast<bool>(t_opt),
              .col_tp       = t_opt
          }
        });
      }
    }

    for (size_t i = 0; i < O.size(); ++i) {
      for (size_t j = i + 1; j < O.size(); ++j) {
        auto const& sa   = O[i];
        auto const& sb   = O[j];
        auto const  tmin = std::max(sa.s_tc, sb.s_tc);

        std::optional<types::HighResolutionTP> t_opt =
          mechanics::detectCollisionSphereSphere(
            sa.s_tc, sa.s_p, sa.s_r, sa.s_v,
            sb.s_tc, sb.s_p, sb.s_r, sb.s_v,
            params.F, tmin, params.dt);

        C.push_back({
          .sphere   = sa,
          .plane    = {},
          .sphere_b = sb,
          .status   = {
              .is_collision = static_cast<bool>(t_opt),
              .col_tp       = t_opt
          }
        });
      }
    }

    return C;
  }


  void sortAndReduce(IntersectDetProcData& C)
  {
    std::erase_if(C, [](auto const& c) {
      return !c.status.is_collision;
    });

    std::ranges::sort(C, [](auto const& a, auto const& b) {
      return *(a.status.col_tp) < *(b.status.col_tp);
    });

    std::unordered_map<size_t, types::HighResolutionTP> earliest;
    std::erase_if(C, [&earliest](auto const& c) {
      auto const s_id = c.sphere.s_id;
      auto const ct   = *(c.status.col_tp);

      if (c.sphere_b.has_value()) {
        auto const s_id_b = c.sphere_b->s_id;
        if (earliest.contains(s_id) || earliest.contains(s_id_b)) return true;
        earliest.emplace(s_id,   ct);
        earliest.emplace(s_id_b, ct);
        return false;
      } else {
        if (!earliest.contains(s_id)) {
          earliest.emplace(s_id, ct);
          return false;
        }
        return earliest[s_id] != ct;
      }
    });
  }


  template <concepts::SolverFixtureLevel2 Fixture_T>
  void simulateObject(Fixture_T&              scenario,
                      SphereGeomDataBlock&    o,
                      types::HighResolutionTP ct,
                      Params const&           params)
  {
    auto const dt     = ct - o.s_tc;
    auto const [ds,a] = mechanics::computeLinearTrajectory(o.s_v, params.F, dt);
    o.s_p  = o.s_p + ds;
    o.s_v  = o.s_v + a;
    o.s_tc = ct;
    scenario.setPosition(o.s_id, o.s_p);
    scenario.setVelocity(o.s_id, o.s_v);
    scenario.setSphereTime(o.s_id, ct);
  }


  void updateCacheProperties(SphereGeomDataBlock&    o,
                             types::HighResolutionTP ct,
                             Params const&           params,
                             types::HighResolutionTP t_0)
  {
    auto const remaining = params.dt - (ct - t_0);
    auto const [ds, a]   = mechanics::computeLinearTrajectory(o.s_v, params.F, remaining);
    o.s_ds = ds;
  }


  template <concepts::SolverFixtureLevel2 Fixture_T>
  void handleFirstCollision(Fixture_T&              scenario,
                            IntersectDetProcData&   C,
                            types::HighResolutionTP t_0,
                            Params const&           params,
                            SphereGeomData&         O,
                            InfPlaneGeomData const& F)
  {
    auto const c = C.front();
    C.erase(C.begin());

    auto const ct = *(c.status.col_tp);

    auto it_a = std::ranges::find_if(O, [&](auto const& o) {
      return o.s_id == c.sphere.s_id;
    });
    if (it_a == O.end()) return;

    simulateObject(scenario, *it_a, ct, params);

    if (c.sphere_b.has_value()) {

      auto it_b = std::ranges::find_if(O, [&](auto const& o) {
        return o.s_id == c.sphere_b->s_id;
      });
      if (it_b == O.end()) return;

      simulateObject(scenario, *it_b, ct, params);

      auto const [new_v_a, new_v_b] =
        mechanics::computeImpactResponseSphereSphere(
          it_a->s_p, it_a->s_v, scenario.rbSphereMass(it_a->s_id),
          it_b->s_p, it_b->s_v, scenario.rbSphereMass(it_b->s_id));

      it_a->s_v = new_v_a;
      it_b->s_v = new_v_b;
      scenario.setVelocity(it_a->s_id, new_v_a);
      scenario.setVelocity(it_b->s_id, new_v_b);

      updateCacheProperties(*it_a, ct, params, t_0);
      updateCacheProperties(*it_b, ct, params, t_0);

      SphereGeomData bounced{ *it_a, *it_b };
      auto const remaining = params.dt - (ct - t_0);
      Params remaining_params{ params.F, remaining };

      auto C_new = detectCollisions(ct, remaining_params, bounced, F);
      for (auto& col : C_new)
        if (col.status.is_collision && *(col.status.col_tp) > ct)
          C.push_back(col);

    } else {

      std::vector<InfPlaneGeomDataBlock> hit_planes;
      hit_planes.push_back(c.plane);

      std::erase_if(C, [&](auto const& other) {
        if (!other.sphere_b.has_value()
            && other.sphere.s_id == c.sphere.s_id
            && other.status.col_tp.has_value()
            && *(other.status.col_tp) == ct) {
          hit_planes.push_back(other.plane);
          return true;
        }
        return false;
      });

      types::Vector3 combined_n{0, 0, 0};
      for (auto const& p : hit_planes)
        combined_n = combined_n + blaze::normalize(p.p_n);
      combined_n = blaze::normalize(combined_n);

      auto const new_v =
        mechanics::computeImpactResponseSphereFixedPlane(it_a->s_v, combined_n);
      it_a->s_v = new_v;
      scenario.setVelocity(it_a->s_id, new_v);

      updateCacheProperties(*it_a, ct, params, t_0);

      auto const remaining = params.dt - (ct - t_0);
      Params remaining_params{ params.F, remaining };

      InfPlaneGeomData remaining_planes;
      std::ranges::copy_if(F, std::back_inserter(remaining_planes), [&](auto const& p) {
        return std::ranges::none_of(hit_planes, [&](auto const& hp) {
          return p.p_id == hp.p_id;
        });
      });

      SphereGeomData single{ *it_a };
      auto C_new = detectCollisions(ct, remaining_params, single, remaining_planes);
      for (auto& col : C_new)
        if (col.status.is_collision && *(col.status.col_tp) > ct)
          C.push_back(col);
    }

    sortAndReduce(C);
  }


  template <concepts::SolverFixtureLevel2 Fixture_T>
  void simulateObjects(Fixture_T&              scenario,
                       SphereGeomData&         O,
                       types::HighResolutionTP t_end,
                       Params const&           params)
  {
    for (auto& o : O) {
      auto const remaining = t_end - o.s_tc;
      auto const [ds, a]   = mechanics::computeLinearTrajectory(o.s_v, params.F, remaining);
      o.s_p  = o.s_p + ds;
      o.s_v  = o.s_v + a;
      o.s_tc = t_end;
      scenario.setPosition(o.s_id, o.s_p);
      scenario.setVelocity(o.s_id, o.s_v);
    }
  }


  template <concepts::SolverFixtureLevel2 Fixture_T>
  void solve(Fixture_T& scenario, types::NanoSeconds timestep)
  {
    Params params;
    params.F  = scenario.externalForces();
    params.dt = timestep;

    auto const t_0 = scenario.get_t_0();

    auto const sphere_ids = scenario.nonFixedSphereRBs();
    auto const plane_ids  = scenario.fixedInfPlaneRBs();

    SphereGeomData O;
    for (auto const id : sphere_ids) {
      scenario.setSphereTime(id, t_0);
      O.push_back({
        .s_id = id,
        .s_p  = scenario.globalFramePosition(id),
        .s_v  = scenario.globalVelocity(id),
        .s_ds = {},
        .s_tc = t_0,
        .s_r  = scenario.rbSphereRadius(id)
      });
    }

    InfPlaneGeomData F;
    for (auto const p_id : plane_ids) {
      F.push_back({
        .p_id = p_id,
        .p_n  = scenario.rbPlaneNormal(p_id),
        .p_q  = scenario.globalFramePosition(p_id)
      });
    }

    computeCache(O, params);

    auto C = detectCollisions(t_0, params, O, F);
    sortAndReduce(C);

    while (!C.empty())
      handleFirstCollision(scenario, C, t_0, params, O, F);

    simulateObjects(scenario, O, t_0 + params.dt, params);

    scenario.advanceTime(timestep);
  }

}   // namespace dte3607::physengine::solver_dev::level2

#endif // DTE3607_PHYSENGINE_SOLVER_DEVELOPMENT_LEVEL2_H
