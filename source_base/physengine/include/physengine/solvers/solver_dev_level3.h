#ifndef DTE3607_PHYSENGINE_SOLVER_DEVELOPMENT_LEVEL3_H
#define DTE3607_PHYSENGINE_SOLVER_DEVELOPMENT_LEVEL3_H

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
#include <unordered_map>

namespace dte3607::physengine::solver_dev::level3
{
using namespace dte3607::physengine::types;

struct Params {
 Vector3  F;
 Duration dt;
};
using AttachmentMap = std::unordered_map<size_t, std::vector<size_t>>;

struct SphereGeomDataBlock {
 size_t           s_id;
 Vector3          s_p;
 Vector3          s_v;
 Vector3          s_ds;
 HighResolutionTP s_tc;
 ValueType        s_r;
 RBState          s_state;
};
using SphereGeomData = std::vector<SphereGeomDataBlock>;

struct InfPlaneGeomDataBlock {
 size_t  p_id;
 Vector3 p_n;
 Vector3 p_q;
};
using InfPlaneGeomData = std::vector<InfPlaneGeomDataBlock>;

struct IntsecStatusDataBlock {
 bool                             is_collision;
 std::optional<HighResolutionTP>  col_tp;
};

struct IntersectDetProcDataBlock {
 SphereGeomDataBlock                sphere;
 InfPlaneGeomDataBlock              plane;
 std::optional<SphereGeomDataBlock> sphere_b;
 IntsecStatusDataBlock              status;
};
using IntersectDetProcData = std::vector<IntersectDetProcDataBlock>;

InfPlaneGeomDataBlock const* findPlane(InfPlaneGeomData const& F, size_t p_id)
{
 auto it = std::ranges::find_if(F, [&](auto const& p) { return p.p_id == p_id; });
 return (it != F.end()) ? &*it : nullptr;
}

Vector3 adjustTrajectory(Vector3 const& ds, Vector3 const& n)
{
 auto const pn      = blaze::normalize(n);
 auto const o       = blaze::cross(ds, pn);
 auto const ds_proj = blaze::cross(pn, o);
 auto const len     = blaze::norm(ds_proj);

 if (len < 1e-9)
   return {0, 0, 0};

 return (ds_proj / len) * blaze::inner(ds, ds_proj);
}

void computeCache(SphereGeomData&         Spheres,
                 Params const&           params,
                 InfPlaneGeomData const& Planes,
                 AttachmentMap const&    attachments)
{
 for (auto& s : Spheres) {
   s.s_ds = mechanics::computeLinearTrajectory(s.s_v, params.F, params.dt).first;

   if (s.s_state == RBState::Resting) {
     s.s_ds = {0, 0, 0};
   }
   else if (s.s_state == RBState::Sliding) {
     if (attachments.contains(s.s_id)) {
       for (auto const plane_id : attachments.at(s.s_id)) {
         auto const* plane = findPlane(Planes, plane_id);
         if (!plane) continue;
         auto const pn  = blaze::normalize(plane->p_n);
         auto const dsn = blaze::inner(s.s_ds, pn);
         if (dsn < 0)
           s.s_ds = adjustTrajectory(s.s_ds, pn);
       }
     }
   }
 }
}
template <concepts::SolverFixtureLevel3 Fixture_T>
void simulateObject(Fixture_T&              scenario,
                   SphereGeomDataBlock&    s,
                   HighResolutionTP        ct,
                   Params const&           params,
                   InfPlaneGeomData const& Planes,
                   AttachmentMap const&    attachments)
{
 auto const dt = ct - s.s_tc;

 if (s.s_state == RBState::Resting) {
   if (attachments.contains(s.s_id)) {
     for (auto const pid : attachments.at(s.s_id)) {
       auto const* plane = findPlane(Planes, pid);
       if (!plane) continue;
       auto const pn = blaze::normalize(plane->p_n);
       auto const d  = plane->p_q + pn * s.s_r - s.s_p;
       auto const dn = blaze::inner(d, pn);
       if (dn > 0) {
         s.s_p = s.s_p + pn * dn;
         scenario.setPosition(s.s_id, s.s_p);
       }
     }
   }

   s.s_tc = ct;
   scenario.setSphereTime(s.s_id, ct);
   return;
 }

 auto [ds, a] = mechanics::computeLinearTrajectory(s.s_v, params.F, dt);

 if (s.s_state == RBState::Sliding && attachments.contains(s.s_id)) {
   for (auto const pid : attachments.at(s.s_id)) {
     auto const* plane = findPlane(Planes, pid);
     if (!plane) continue;
     auto const pn  = blaze::normalize(plane->p_n);
     auto const dsn = blaze::inner(ds, pn);
     if (dsn < 0)
       ds = adjustTrajectory(ds, pn);
   }
 }

 s.s_p  = s.s_p + ds;
 s.s_v  = s.s_v + a;
 s.s_tc = ct;

 scenario.setPosition(s.s_id, s.s_p);
 scenario.setVelocity(s.s_id, s.s_v);
 scenario.setSphereTime(s.s_id, ct);
}

void updateCacheProperties(SphereGeomDataBlock& s,
                          HighResolutionTP     ct,
                          Params const&        params,
                          HighResolutionTP     t_0)
{
 auto const remaining = params.dt - (ct - t_0);
 auto const [ds, a]   = mechanics::computeLinearTrajectory(s.s_v, params.F, remaining);
 s.s_ds = ds;
}
void detectStateChange(SphereGeomDataBlock&                      s,
                      std::vector<InfPlaneGeomDataBlock> const& c_planes)
{
 constexpr ValueType eps = 1e-6;

 for (auto const& plane : c_planes) {
   auto const pn = blaze::normalize(plane.p_n);
   auto const vn = blaze::inner(s.s_v, pn);
   if (vn > eps)
     return;
 }

 Vector3 combined_n{0, 0, 0};
 for (auto const& p : c_planes)
   combined_n = combined_n + blaze::normalize(p.p_n);

 auto const combined_pn = blaze::normalize(combined_n);
 auto const v_tangent   = s.s_v - combined_pn * blaze::inner(s.s_v, combined_pn);
 auto const tangent_len = blaze::norm(v_tangent);

 if (tangent_len < eps)
   s.s_state = RBState::Resting;
 else
   s.s_state = RBState::Sliding;
}

IntersectDetProcData detectCollisions(HighResolutionTP        t_0,
                                     Params const&           params,
                                     SphereGeomData const&   Spheres,
                                     InfPlaneGeomData const& Planes,
                                     AttachmentMap&          attachments)
{
 IntersectDetProcData C;

          // Sphere-Plane
 for (auto const& s : Spheres) {
   if (s.s_state == RBState::Resting) continue;

   for (auto const& p : Planes) {
     if (attachments.contains(s.s_id)) {
       auto const& attached = attachments.at(s.s_id);
       if (std::ranges::find(attached, p.p_id) != attached.end())
         continue;

     }

     std::optional<HighResolutionTP> t_opt =
       mechanics::detectCollisionSphereFixedPlane(
         s.s_tc, s.s_p, s.s_r, s.s_v,
         p.p_q, p.p_n,
         params.F, t_0, params.dt);

     C.push_back({
       .sphere   = s,
       .plane    = p,
       .sphere_b = std::nullopt,
       .status   = { .is_collision = static_cast<bool>(t_opt), .col_tp = t_opt }
     });
   }
 }

          // Sphere-Sphere
 for (size_t i = 0; i < Spheres.size(); ++i) {
   for (size_t j = i + 1; j < Spheres.size(); ++j) {
     auto const& sa           = Spheres[i];
     auto const& sb           = Spheres[j];
     auto const  tmin         = std::max(sa.s_tc, sb.s_tc);
     auto const  remaining_dt = params.dt - (tmin - t_0);

     std::optional<HighResolutionTP> t_opt =
       mechanics::detectCollisionSphereSphere(
         sa.s_tc, sa.s_p, sa.s_r, sa.s_v,
         sb.s_tc, sb.s_p, sb.s_r, sb.s_v,
         params.F, tmin, remaining_dt);

     C.push_back({
       .sphere   = sa,
       .plane    = {},
       .sphere_b = sb,
       .status   = { .is_collision = static_cast<bool>(t_opt), .col_tp = t_opt }
     });
   }
 }

 return C;
}


void sortAndReduce(IntersectDetProcData& C)
{
 std::erase_if(C, [](auto const& c) { return !c.status.is_collision; });

 std::ranges::sort(C, [](auto const& a, auto const& b) {
   return *(a.status.col_tp) < *(b.status.col_tp);
 });

 std::unordered_map<size_t, HighResolutionTP> reduced;
 std::erase_if(C, [&reduced](auto const& c) {
   auto const s_id = c.sphere.s_id;
   auto const ct   = *(c.status.col_tp);

   if (c.sphere_b.has_value()) {
     auto const s_id_b = c.sphere_b->s_id;
     if (reduced.contains(s_id) || reduced.contains(s_id_b)) return true;
     reduced.emplace(s_id,   ct);
     reduced.emplace(s_id_b, ct);
     return false;
   } else {
     if (!reduced.contains(s_id)) { reduced.emplace(s_id, ct); return false; }
     return reduced[s_id] != ct;
   }
 });
}

  void predictStateChange(SphereGeomDataBlock&    s,
                      InfPlaneGeomData const& Planes,
                      AttachmentMap&          attachments)
  {
  std::vector<InfPlaneGeomDataBlock> s_planes;
  if (attachments.contains(s.s_id))
  for (auto pid : attachments.at(s.s_id))
    if (auto const* p = findPlane(Planes, pid))
      s_planes.push_back(*p);

  // if (!s_planes.empty())
  //   detectStateChange(s, s_planes);
  // else
  //   s.s_state = RBState::Sliding;

  s.s_state = RBState::Free;
  if (!s_planes.empty()) {
  bool velIntoP = false;
  for (auto const& p : s_planes) {
    auto pn = blaze::normalize(p.p_n);
    if (blaze::inner(s.s_v, pn) < -1e-6) {
      velIntoP = true;
      break;
    }
  }
  if (!velIntoP)
    detectStateChange(s, s_planes);
  }

  if (s.s_state == RBState::Free)
  attachments.erase(s.s_id);
}


template <concepts::SolverFixtureLevel3 Fixture_T>
void handleFirstCollision(Fixture_T&              scenario,
                         IntersectDetProcData&   C,
                         HighResolutionTP        t_0,
                         Params const&           params,
                         SphereGeomData&         Spheres,
                         InfPlaneGeomData const& Planes,
                         AttachmentMap&          attachments)
{
 auto const c = C.front();
 C.erase(C.begin());

 auto const ct = *(c.status.col_tp);

 auto it_a = std::ranges::find_if(Spheres, [&](auto const& s) {
   return s.s_id == c.sphere.s_id;
 });

 auto& sa = *it_a;
 simulateObject(scenario, sa, ct, params, Planes, attachments);

          //Sphere-Sphere
 if (c.sphere_b.has_value()) {
   auto it_b = std::ranges::find_if(Spheres, [&](auto const& s) {
     return s.s_id == c.sphere_b->s_id;
   });

   auto& sb = *it_b;
   simulateObject(scenario, sb, ct, params, Planes, attachments);

   auto const [new_v_a, new_v_b] =
     mechanics::computeImpactResponseSphereSphere(
       sa.s_p, sa.s_v, scenario.rbSphereMass(sa.s_id),
       sb.s_p, sb.s_v, scenario.rbSphereMass(sb.s_id));

   auto const fa = scenario.rbSphereMaxFrictionCoef(sa.s_id);
   auto const fb = scenario.rbSphereMaxFrictionCoef(sb.s_id);
   auto const ft = fa * fb;
   auto const fd = std::min(ValueType{1}, ft);

   sa.s_v = new_v_a * (ValueType{1} - fd);
   sb.s_v = new_v_b * (ValueType{1} - fd);

   scenario.setVelocity(sa.s_id, sa.s_v);
   scenario.setVelocity(sb.s_id, sb.s_v);

   updateCacheProperties(sa, ct, params, t_0);
   updateCacheProperties(sb, ct, params, t_0);

   predictStateChange(sa, Planes, attachments);
   predictStateChange(sb, Planes, attachments);

   auto const remaining = params.dt - (ct - t_0);
   Params remaining_params{ params.F, remaining };
   SphereGeomData bounced{ sa, sb };
   auto C_new = detectCollisions(ct, remaining_params, bounced, Planes, attachments);
   for (auto& col : C_new) {
     if (!col.status.is_collision) continue;
     if (*(col.status.col_tp) <= ct) continue;

     bool same_pair = col.sphere_b.has_value()
                      && ((col.sphere.s_id == sa.s_id && col.sphere_b->s_id == sb.s_id)
                          ||  (col.sphere.s_id == sb.s_id && col.sphere_b->s_id == sa.s_id));
     if (same_pair) continue;

     C.push_back(col);
   }

   scenario.setRbState(sa.s_id, sa.s_state);
   scenario.setRbState(sb.s_id, sb.s_state);
 }
 // Sphere-Plane
 else {
   std::vector<InfPlaneGeomDataBlock> c_planes;
   c_planes.push_back(c.plane);

   std::erase_if(C, [&](auto const& other) {
     if (!other.sphere_b.has_value()
         && other.sphere.s_id == c.sphere.s_id
         && other.status.col_tp.has_value()
         && *(other.status.col_tp) == ct) {
       c_planes.push_back(other.plane);
       return true;
     }
     return false;
   });

   Vector3 combined_n{0, 0, 0};
   for (auto const& p : c_planes)
     combined_n = combined_n + blaze::normalize(p.p_n);
   combined_n = blaze::normalize(combined_n);

   auto const new_v =
     mechanics::computeImpactResponseSphereFixedPlane(sa.s_v, combined_n);
   sa.s_v = new_v;
   scenario.setVelocity(sa.s_id, new_v);

   detectStateChange(sa, c_planes);
   updateCacheProperties(sa, ct, params, t_0);

   if (sa.s_state != RBState::Free) {
     std::vector<size_t> attached;
     for (auto const& p : c_planes)
       attached.push_back(p.p_id);
     attachments[sa.s_id] = attached;
   } else {
     attachments.erase(sa.s_id);
   }

   if (sa.s_state == RBState::Sliding) {
     auto const fc_sphere = scenario.rbSphereMaxFrictionCoef(sa.s_id);
     auto const fc_plane  = scenario.rbPlaneMaxFrictionCoef(c.plane.p_id);
     ValueType const ft   = fc_sphere * fc_plane;
     auto const fd        = std::min(ValueType{1}, std::pow(ft, 1.0));

     sa.s_v = sa.s_v * (1.0 - fd);
     scenario.setVelocity(sa.s_id, sa.s_v);
     updateCacheProperties(sa, ct, params, t_0);
   }
   scenario.setRbState(sa.s_id, sa.s_state);

   auto const remaining = params.dt - (ct - t_0);
   Params remaining_params{ params.F, remaining };

   InfPlaneGeomData remaining_planes;
   std::ranges::copy_if(Planes, std::back_inserter(remaining_planes), [&](auto const& p) {
     return std::ranges::none_of(c_planes, [&](auto const& cp) {
       return p.p_id == cp.p_id;
     });
   });
   SphereGeomData single{sa};
   auto C_new = detectCollisions(ct, remaining_params, single, sa.s_state == RBState::Free ? Planes : remaining_planes,
                                           attachments);
   for (auto& col : C_new)
     if (col.status.is_collision && *(col.status.col_tp) > ct)
       C.push_back(col);
 }

 sortAndReduce(C);
}

template <concepts::SolverFixtureLevel3 Fixture_T>
void simulateObjects(Fixture_T&              scenario,
                    SphereGeomData&         Spheres,
                    HighResolutionTP        t_end,
                    Params const&           params,
                    InfPlaneGeomData const& Planes,
                    AttachmentMap&          attachments)
{
 for (auto& s : Spheres) {
   auto const remaining = t_end - s.s_tc;

   if (s.s_state == RBState::Resting) {
     if (attachments.contains(s.s_id)) {
       for (auto const pid : attachments.at(s.s_id)) {
         auto const* plane = findPlane(Planes, pid);
         if (!plane) continue;
         auto const pn = blaze::normalize(plane->p_n);
         auto const d  = plane->p_q + pn * s.s_r - s.s_p;
         auto const dn = blaze::inner(d, pn);
         if (std::abs(dn) > 1e-6) {
           s.s_p = s.s_p + pn * dn;
           scenario.setPosition(s.s_id, s.s_p);
         }
       }
     }
     scenario.setVelocity(s.s_id, {0, 0, 0});
     scenario.setRbState(s.s_id, s.s_state);
     s.s_tc = t_end;
     continue;
   }



   if (s.s_state == RBState::Sliding) {
     Vector3 pn{0,0,0};
     ValueType fc_plane = 1;
     if (attachments.contains(s.s_id)) {
       for (auto const plane_id : attachments.at(s.s_id)) {
         auto const* plane = findPlane(Planes, plane_id);
         if (!plane) continue;
         pn+=plane->p_n;
         fc_plane*=scenario.rbPlaneMaxFrictionCoef(plane->p_id);
       }
     }
     auto const fc_sphere = scenario.rbSphereMaxFrictionCoef(s.s_id);
     ValueType const ft  = fc_sphere * fc_plane;

     auto const vn = blaze::inner(s.s_v, pn);
     s.s_v = s.s_v - pn * vn;
       pn=blaze::normalize(pn);
     Vector3 const g_tangent = params.F - pn * blaze::inner(params.F, pn);
     auto [ds,a]=mechanics::computeLinearTrajectory(s.s_v, g_tangent, remaining);
     s.s_ds=ds;
     s.s_v+=a;

     auto const dsn = blaze::inner(s.s_ds, pn);
     if (dsn < 0)
       s.s_ds = adjustTrajectory(s.s_ds, pn);

     auto const dt_s      = utils::toDtScalar(remaining);
     auto const fd        = std::min(ValueType{1}, std::pow(ft, dt_s));
     s.s_v = s.s_v * (1.0 - fd);
   }

   if (s.s_state == RBState::Free){
   auto const [ds,a] = mechanics::computeLinearTrajectory(s.s_v, params.F, remaining);
     s.s_ds = ds;
     s.s_v += a;

   }
   s.s_p  = s.s_p + s.s_ds;
   s.s_tc = t_end;
   scenario.setRbState(s.s_id, s.s_state);
   scenario.setPosition(s.s_id, s.s_p);
   scenario.setVelocity(s.s_id, s.s_v);
 }
}


template <concepts::SolverFixtureLevel3 Fixture_T>
void solve(Fixture_T& scenario, types::NanoSeconds timestep)
{
 Params params;
 params.F  = scenario.externalForces();
 params.dt = timestep;

 auto const t_0        = scenario.get_t_0();
 auto const sphere_ids = scenario.nonFixedSphereRBs();
 auto const plane_ids  = scenario.fixedInfPlaneRBs();
 SphereGeomData Spheres;
 for (auto const id : sphere_ids) {
   scenario.setSphereTime(id, t_0);
   Spheres.push_back({
     .s_id    = id,
     .s_p     = scenario.globalFramePosition(id),
     .s_v     = scenario.globalVelocity(id),
     .s_ds    = {},
     .s_tc    = t_0,
     .s_r     = scenario.rbSphereRadius(id),
     .s_state = scenario.rbState(id)
   });
 }

 InfPlaneGeomData Planes;
 for (auto const p_id : plane_ids) {
   Planes.push_back({
     .p_id = p_id,
     .p_n  = scenario.rbPlaneNormal(p_id),
     .p_q  = scenario.globalFramePosition(p_id)
   });
 }

 AttachmentMap attachments;
 for (auto& s : Spheres) {
   std::vector<size_t> attached;
   for (auto const& plane : Planes) {
     auto const pn = blaze::normalize(plane.p_n);
     auto const d  = (plane.p_q + pn * s.s_r) - s.s_p;
     auto const dn = blaze::inner(d, pn);
     if (std::abs(dn) < 1e-4)
       attached.push_back(plane.p_id);
   }

   if (!attached.empty()) {
     attachments[s.s_id] = attached;
     auto speed = blaze::norm(s.s_v);
     if (speed > 0.05)
     {
       s.s_state = RBState::Sliding;
     }
     else
       s.s_state = RBState::Resting;
   }

 }

 computeCache(Spheres, params, Planes, attachments);

 auto C = detectCollisions(t_0, params, Spheres, Planes, attachments);
 sortAndReduce(C);

 while (!C.empty())
   handleFirstCollision(scenario, C, t_0, params, Spheres, Planes, attachments);

 simulateObjects(scenario, Spheres, t_0 + params.dt, params, Planes, attachments);

 scenario.advanceTime(timestep);
}

} // namespace dte3607::physengine::solver_dev::level3

#endif // DTE3607_PHYSENGINE_SOLVER_DEVELOPMENT_LEVEL3_H
