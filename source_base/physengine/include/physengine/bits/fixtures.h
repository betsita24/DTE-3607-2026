#ifndef DTE3607_PHYSENGINE_FIXTURES_H
#define DTE3607_PHYSENGINE_FIXTURES_H

#include "types.h"
#include "types_oop.h"

// stl
#include <variant>
#include <random>

namespace dte3607::physengine::fixtures
{


  struct FixtureLevel1 {

    /*** API concept required types ***/

    // Types
    using ValueType   = types::Point3::ElementType;
    using Point3      = types::Point3;
    using Point3H     = types::Point3H;
    using Vector3     = types::Vector3;
    using Vector3H    = types::Vector3H;
    using SpaceObject = types::ProjectiveSpaceObject;
    using Timepoint   = types::HighResolutionTP;

    // Fixture types
    using Forces = types::Vector3;


    /*** API concept required methods ***/

    // Global properties
    size_t noRigidBodies() const { return spheres.size(); }
    void   setGravity([[maybe_unused]] Forces G) {external_forces=G;}
    Forces externalForces(){return external_forces;}
    // RB properties
    types::Point3 globalFramePosition([[maybe_unused]] size_t rid) const
    {
      return {spheres[rid].tr};
    }

    /*** Fixture unit-test setup API ***/
    size_t createSphere([[maybe_unused]] ValueType radius      = 1.,
                        [[maybe_unused]] Vector3   velocity    = {0, 0, 0},
                        [[maybe_unused]] Vector3   translation = {0, 0, 0})
    {
      spheres.push_back({radius,velocity,translation});
      return spheres.size()-1;
    }
    void setPosition(size_t rid,Vector3 position){
      spheres[rid].tr=position;
    }
    Vector3 getVelocity(size_t rid){
      return spheres[rid].v;
    }
    /*** END API requirements ***/
    struct Sphere{
      ValueType r;
      Vector3 v;
      Vector3 tr;
    };
    std::vector<Sphere> spheres;
    Forces external_forces={0,0,0};

  };



  struct FixtureLevel2 {

    /*** API concept required types ***/

             // Types
    using ValueType   = types::Point3::ElementType;
    using Point3      = types::Point3;
    using Point3H     = types::Point3H;
    using Vector3     = types::Vector3;
    using Vector3H    = types::Vector3H;
    using SpaceObject = types::ProjectiveSpaceObject;
    using Timepoint   = types::HighResolutionTP;

             // Fixture types
    using Forces = types::Vector3;



    /*** API concept required methods ***/

             // Environment
    void setGravity(Forces F) {
      external_forces=F;
    }
    void advanceTime(types::NanoSeconds dt){
      t_0 += dt;
    }
    // RBs
    size_t              noRigidBodies() const {
      return spheres.size();
    }
    std::vector<size_t> nonFixedSphereRBs() const {
      std::vector<size_t> ids;
      for (size_t i = 0; i < spheres.size(); ++i) {
        ids.push_back(i);
      }
      return ids;
    }
    std::vector<size_t> fixedInfPlaneRBs() const {
      std::vector<size_t> ids;
      for (size_t i = 0; i < fixed_planes.size(); ++i) {
        ids.push_back(spheres.size() + i);
      }
      return ids;
    }

    ValueType rbSphereRadius([[maybe_unused]] size_t s_rid) const { return spheres[s_rid].r; }
    Vector3   rbPlaneNormal([[maybe_unused]] size_t p_rid) const { return  fixed_planes[p_rid - spheres.size()].n; }

             // RB properties
    types::Point3 globalFramePosition([[maybe_unused]] size_t rid) const
    {
      if (rid < spheres.size()) {
        return spheres[rid].tr;
      }
      else {
        return fixed_planes[rid - spheres.size()].tr;
      }
    }

    ValueType rbSphereMass(size_t rid) const {
      return spheres[rid].mass;
    }


    //Added
    void setPosition(size_t rid, Vector3 position)
    {
      if (rid < spheres.size()) {
        spheres[rid].tr = position;
      }
    }
    Vector3 globalVelocity(size_t rid) const{
      return spheres[rid].v;
    }
    void setVelocity(size_t rid,Vector3 velocity){
      spheres[rid].v=velocity;
    }
    Timepoint getSphereTime(size_t rid) const {
      return spheres[rid].tc;
    }
    void setSphereTime(size_t rid, Timepoint tc) {
      spheres[rid].tc = tc;
    }
    Timepoint get_t_0() const{
      return t_0;
    }
    Forces externalForces() const{
      return external_forces;
    }

    /*** Fixture unit-test setup API ***/

    size_t createSphere([[maybe_unused]] ValueType radius      = 1.,
                        [[maybe_unused]] Vector3   velocity    = {0, 0, 0},
                        [[maybe_unused]] Vector3   translation = {0, 0, 0},
                        [[maybe_unused]] ValueType mass        = 1. )
    {
      spheres.push_back({
        .r=radius,
        .mass = mass,
        .v=velocity,
        .tr=translation,
        .tc=t_0
      });
      return spheres.size()-1;
    }

    size_t createFixedInfPlane([[maybe_unused]] Vector3 normal      = {0, 1, 0},
                               [[maybe_unused]] Vector3 translation = {0, 0, 0})
    {
      fixed_planes.push_back({
        .n=normal,
        .tr=translation
      });
      return spheres.size() + fixed_planes.size() - 1;
    }

    /*** END API requirements ***/
    struct Sphere{
      ValueType r;
      ValueType mass;
      Vector3 v;
      Vector3 tr;
      Timepoint tc;
    };

    struct FixedPlane{
      Vector3 n;
      Vector3 tr;
    };
    std::vector<Sphere> spheres;
    std::vector<FixedPlane> fixed_planes;
    Forces external_forces={0,0,0};
    Timepoint t_0= types::HighResolutionClock::now();

  };


  struct FixtureLevel3 {

    /*** API concept required types ***/

    // Types
    using ValueType   = types::Point3::ElementType;
    using Point3      = types::Point3;
    using Point3H     = types::Point3H;
    using Vector3     = types::Vector3;
    using Vector3H    = types::Vector3H;
    using SpaceObject = types::ProjectiveSpaceObject;
    using Timepoint   = types::HighResolutionTP;

    // Fixture types
    using Forces = types::Vector3;

    // RigidBody types
    using RBState = types::RBState;


    /*** API concept required methods ***/

    // Environment
    void setGravity(Forces g) {
      external_forces=g;
    }
    void advanceTime(types::NanoSeconds dt)
    {
      t_0 += dt;
    }
    ValueType generateRandomNum() const{
      std::random_device rd;
      std::mt19937 gen(rd());
      std::uniform_real_distribution<ValueType> dist(0.0, 1.0);
      ValueType x = dist(gen);
      return x;
    }
    ValueType rbPlaneMaxFrictionCoef() const {
      return generateRandomNum();
    }
    ValueType rbSphereMaxFrictionCoef() const {
      return generateRandomNum();
      }
    ValueType rbPlaneMaxFrictionCoef(size_t rid) const {
      return planes.at(rid - spheres.size()).f_coef;
    }

    ValueType rbSphereMaxFrictionCoef(size_t rid) const {
      return spheres.at(rid).f_coef;
    }
    RBState rbState([[maybe_unused]] size_t rid) const {
      return spheres.at(rid).state; }
    void setRbState(size_t s_id,RBState state){
      spheres[s_id].state=state;
    }
    // RBs
    size_t              noRigidBodies() const {
      return spheres.size()+planes.size();;
    }
    std::vector<size_t> nonFixedSphereRBs() const {
      std::vector<size_t> ids;
      for (size_t i = 0; i < spheres.size(); ++i) {
        ids.push_back(i);
      }
      return ids;
    }
    std::vector<size_t> fixedInfPlaneRBs() const {
      std::vector<size_t> ids;
      for (size_t i = 0; i < planes.size(); ++i) {
        ids.push_back(spheres.size() + i);
      }
      return ids;
    }

    ValueType rbSphereRadius([[maybe_unused]] size_t s_rid) const { return spheres[s_rid].r; }
    Vector3   rbPlaneNormal([[maybe_unused]] size_t p_rid) const { return  planes[p_rid - spheres.size()].n; }

             // RB properties
    types::Point3 globalFramePosition([[maybe_unused]] size_t rid) const
    {
      if (rid < spheres.size()) {
        return spheres[rid].p;
      }
      else {
        return planes[rid - spheres.size()].q;
      }
    }

    //Added
    void setPosition(size_t rid, Vector3 position)
    {
      if (rid < spheres.size()) {
        spheres[rid].p = position;
      }
    }
    Vector3 globalVelocity(size_t rid) const{
      return spheres[rid].v;
    }
    void setVelocity(size_t rid,Vector3 velocity){
      spheres[rid].v=velocity;
    }
    Timepoint getSphereTime(size_t rid) const {
      return spheres[rid].s_tc;
    }

    void setSphereTime(size_t rid, Timepoint tc) {
      spheres[rid].s_tc = tc;
    }
    Timepoint get_t_0() const{
      return t_0;
    }

    Forces externalForces() const {return external_forces;}

    ValueType rbSphereMass(size_t rid) const {
      return spheres[rid].m;
    }

    /*** Fixture unit-test setup API ***/

    size_t createSphere([[maybe_unused]] ValueType radius      = 1.,
                        [[maybe_unused]] Vector3   velocity    = {0, 0, 0},
                        [[maybe_unused]] Vector3   translation = {0, 0, 0},
                        [[maybe_unused]] RBState   initial_state = RBState::Free,
                        [[maybe_unused]] ValueType friction_coef = 0.,
                        [[maybe_unused]] ValueType mass          = 1.)
    {
      spheres.push_back({
        .r=radius,
        .v=velocity,
        .w=Vector3{0,0,0},
        .p=translation,
        .state=initial_state,
        .f_coef=friction_coef,
        .m=mass,
        .s_tc=t_0
      });
      return spheres.size()-1;
    }

    size_t createFixedInfPlane([[maybe_unused]] Vector3 normal      = {0, 1, 0},
                               [[maybe_unused]] Vector3 translation = {0, 0, 0},
                               [[maybe_unused]] ValueType friction_coef = 0.)
    {

      planes.push_back({normal,translation,friction_coef});
      return spheres.size() +  planes.size()-1;
    }


    /*** END API requirements ***/
    struct Sphere{
      ValueType r;
      Vector3 v;
      Vector3 w;
      Vector3 p;
      RBState state;
      ValueType f_coef;
      ValueType m;
      Timepoint s_tc;
    };
    std::vector<Sphere> spheres;

    struct Plane{
      Vector3 n;
      Vector3 q;
      ValueType f_coef;
    };

    std::vector<Plane> planes;
    Forces external_forces{0,0,0};
    Timepoint t_0= types::HighResolutionClock::now();


  };


  struct FixtureLevel4 {

    /*** API concept required types ***/

    // Types
    using ValueType   = types::Point3::ElementType;
    using Point3      = types::Point3;
    using Point3H     = types::Point3H;
    using Vector3     = types::Vector3;
    using Vector3H    = types::Vector3H;
    using SpaceObject = types::ProjectiveSpaceObject;
    using Timepoint   = types::HighResolutionTP;

    // Fixture types
    using Forces = types::Vector3;

    // RigidBody types
    using RBState = types::RBState;



    /*** END API requirements ***/
  };


}   // namespace dte3607::physengine::fixtures


#endif   // DTE3607_PHYSENGINE_FIXTURES_H
