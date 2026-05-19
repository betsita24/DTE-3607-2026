#include "dte3607_types.h"


namespace frb
{

  SpaceObjectBase::SpaceObject& SpaceObjectBase::spaceObject()
  {
    return m_object;
  }

  const SpaceObjectBase::SpaceObject& SpaceObjectBase::spaceObject() const
  {
    return m_object;
  }

  SpaceObjectBase::SpaceObject::ASFrameH SpaceObjectBase::pFrame() const
  {
    return spaceObject().pSpaceFrameParent();
  }

  SpaceObjectBase::SpaceObject::Frame SpaceObjectBase::vFrame() const
  {
    return spaceObject().vSpaceFrameParent();
  }

  SpaceObjectBase::Point3 SpaceObjectBase::globalFramePosition() const
  {
    return m_object.frameOriginParent();
  }

  rb_shapes::GodotShape::GodotShape(PhysicsServer::ShapeType p_shape_type)
    : m_shape_type{p_shape_type}
  {
  }

  rb_shapes::SphereRB::SphereRB(const ValueType& radius)
    : Shape(PhysicsServer::ShapeType::SHAPE_SPHERE), m_radius{radius}
  {
  }

  SpaceObjectBase::Point3 rb_shapes::SphereRB::point() const
  {
    return spaceObject().frameOriginParent();
  }

  SpaceObjectBase::ValueType rb_shapes::SphereRB::radius() const
  {
    return m_radius;
  }

  SpaceObjectBase::Point3 rb_shapes::SphereRB::centerOfMass() const
  {
    return point();
  }

  void rb_shapes::SphereRB::setDataFromGodot(const Variant& p_data)
  {
    real_t radius = p_data;
    m_radius      = radius;

    std::cout << "setting radius of " << m_shape_rid.get_id() << " to "
              << m_radius << '\n';
  }

  rb_shapes::PlaneRB::PlaneRB(const types::Vector3& n)
    : Shape(PhysicsServer::ShapeType::SHAPE_PLANE), m_n{n}
  {
  }

  SpaceObjectBase::Point3 rb_shapes::PlaneRB::point() const
  {
    return spaceObject().frameOriginParent();
  }

  SpaceObjectBase::Vector3 rb_shapes::PlaneRB::normal() const
  {
    return spaceObject().vSpaceFrameParent() * m_n;
  }

  SpaceObjectBase::Point3 rb_shapes::PlaneRB::centerOfMass() const
  {
    return point();
  }

  void rb_shapes::PlaneRB::setDataFromGodot(const Variant& p_data) {
    Plane plane = p_data;
    auto const& p_n = plane.normal;
    m_n[0] = p_n[0];
    m_n[1] = p_n[1];
    m_n[2] = p_n[2];

    std::cout << "setting normal of " << m_shape_rid.get_id() << " to ("
              << m_n[0] << ", " << m_n[1] << ", " << m_n[2] << ")" << '\n';

  }

  SpaceObjectBase::ValueType RigidBodyPart::frictionCoef() const
  {
    return m_friction_coef;
  }

  void RigidBodyPart::setFrictionCoef(const ValueType& friction_coef)
  {
    m_friction_coef
      = std::clamp(friction_coef, frictionCoefMin, frictionCoefMax);
  }

  SpaceObjectBase::ValueType RigidBodyPart::mass() const { return m_mass; }

  void RigidBodyPart::setMass(const ValueType& mass) { m_mass = mass; }

  SpaceObjectBase::Point3 RigidBodyPart::centerOfMass() const
  {

    return m_shape->centerOfMass();   // Multiplied with frame or something
  }

  RigidBodyPart::Shape* RigidBodyPart::shape() { return m_shape; }

  const RigidBodyPart::Shape* RigidBodyPart::shape() const { return m_shape; }

  RigidBody::RigidBody(const std::string& name) : m_name{name} {}

  RigidBody::Vector3 RigidBody::velocity() const { return m_velocity; }

  void RigidBody::addAcceleration(const types::Vector3& a) { m_velocity += a; }

  void RigidBody::setVelocity(const types::Vector3& v) { m_velocity = v; }

  RigidBody::Vector3 RigidBody::centerOfMass()
  {

    // Descr
    // Sum of com. of parts avgd. wrt. individual weight
    auto com = Vector3(0);
    for (auto const& p : m_parts) com += p->centerOfMass();
    return vFrame() * com;
  }

  RigidBody::Mode& RigidBody::mode() { return m_mode; }

  RigidBody::State& RigidBody::state() { return m_state; }

  size_t Fixture::noRigidBodies() const
  {
    return m_rigid_bodies.size();
  }

  Fixture::Forces Fixture::externalForces() const
  {
    return m_forces;
  }

  void Fixture::setGravity(Forces G) { m_forces = G; }

  types::Point3 Fixture::globalFramePosition(size_t rid) const
  {
    return m_rigid_bodies[rid]->globalFramePosition();
  }

  types::Vector3 Fixture::globalVelocity(size_t rid) const
  {
    return m_rigid_bodies[rid]->velocity();
  }

  RigidBody::Mode Fixture::mode(size_t rid) const
  {
    return m_rigid_bodies[rid]->mode();
  }

  void Fixture::translateParent(size_t rid, Vector3 lin_trajectory)
  {
    m_rigid_bodies[rid]->m_object.translateParent(lin_trajectory);
  }

  void Fixture::setVelocity(size_t rid, Vector3 velocity)
  {
    m_rigid_bodies[rid]->setVelocity(velocity);
  }

  void Fixture::addAcceleration(size_t rid, Vector3 accel)
  {
    m_rigid_bodies[rid]->addAcceleration(accel);
  }

  void Fixture::setPosition(size_t rid, Point3 p) {
    auto p0 = globalFramePosition(rid);
    auto trans_v = p - p0;
    translateParent(rid, trans_v);
    //    std::cout << "Translate parent: (" << trans_v[0] << ", " << trans_v[1]
    //              << ", " << trans_v[2] << ")\n";
  }

  Fixture::Timepoint Fixture::get_t_0() const
  {
    return m_t_0;
  }

  Fixture::Timepoint Fixture::getSphereTime(size_t rid) const
  {
    return m_rigid_bodies.at(rid)->m_timepoint;
  }

  void Fixture::setSphereTime(size_t rid, Timepoint tc)
  {
    m_rigid_bodies.at(rid)->m_timepoint = tc;
  }
  Fixture::ValueType Fixture::rbSphereMass(size_t rid) const
  {
    return m_rigid_bodies.at(rid)->m_parts.at(0)->mass();
  }
  void Fixture::advanceTime(types::NanoSeconds dt)
  {

    m_t_0 += dt;


  }
  Fixture::RBState Fixture::rbState(size_t rid) const
  {
    switch (m_rigid_bodies.at(rid)->m_state) {
      case RigidBody::State::Free:
        return types::RBState::Free;
      case RigidBody::State::Resting:
        return types::RBState::Resting;
      case RigidBody::State::Sliding:
        return types::RBState::Sliding;
      case RigidBody::State::Rolling:
        return types::RBState::Rolling;
    }

    return types::RBState::Free;
  }

  void Fixture::setRbState(size_t rid, RBState state)
  {
    switch (state) {
      case types::RBState::Free:
        m_rigid_bodies.at(rid)->m_state = RigidBody::State::Free;
        break;
      case types::RBState::Resting:
        m_rigid_bodies.at(rid)->m_state = RigidBody::State::Resting;
        break;
      case types::RBState::Sliding:
        m_rigid_bodies.at(rid)->m_state = RigidBody::State::Sliding;
        break;
      case types::RBState::Rolling:
        m_rigid_bodies.at(rid)->m_state = RigidBody::State::Rolling;
        break;
    }
  }
  Fixture::ValueType Fixture::rbSphereMaxFrictionCoef(size_t rid) const
  {
    if (rid >= m_rigid_bodies.size()) {
      return 0.0;
    }

    if (m_rigid_bodies.at(rid)->m_parts.empty()) {
      return 0.0;
    }

    return m_rigid_bodies.at(rid)->m_parts.at(0)->frictionCoef();
  }

  Fixture::ValueType Fixture::rbPlaneMaxFrictionCoef(size_t rid) const
  {
    if (rid >= m_rigid_bodies.size()) {
      return 0.0;
    }

    if (m_rigid_bodies.at(rid)->m_parts.empty()) {
      return 0.0;
    }

    return m_rigid_bodies.at(rid)->m_parts.at(0)->frictionCoef();
  }

}   // namespace frb
