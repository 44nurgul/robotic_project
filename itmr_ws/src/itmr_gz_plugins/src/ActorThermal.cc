// ActorThermal: gz-sim system that makes <actor> models visible to the
// thermal camera.
//
// Why: gz-sim's Thermal system writes a Temperature component to the entity
// it is attached to, but RenderUtil only copies that value to the rendering
// visual for <visual> entities (RenderUtilPrivate::CreateVisual). For actors
// (RenderUtil "actors" loop) only the semantic label is copied, so the skinned
// mesh never gets the "temperature" user data and stays at ambient.
//
// What this does: reads the actor's Temperature component (set by the
// standard Thermal system) and, in the rendering thread, sets the same
// "temperature" user data on the actor's visual. Nothing else is changed.
//
// Usage (inside <actor>, after the Thermal plugin):
//   <plugin filename="gz-sim-thermal-system" name="gz::sim::systems::Thermal">
//     <temperature>310.0</temperature>
//   </plugin>
//   <plugin filename="itmr-actor-thermal-system" name="itmr::ActorThermal"/>

#include <cstdint>
#include <list>
#include <memory>
#include <mutex>

#include <gz/common/Console.hh>
#include <gz/common/Event.hh>
#include <gz/plugin/Register.hh>
#include <gz/rendering/RenderingIface.hh>
#include <gz/rendering/Scene.hh>
#include <gz/rendering/Visual.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/EventManager.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/Actor.hh>
#include <gz/sim/components/Temperature.hh>
#include <gz/sim/rendering/Events.hh>

namespace itmr
{
class ActorThermal
  : public gz::sim::System,
    public gz::sim::ISystemConfigure,
    public gz::sim::ISystemPreUpdate
{
public:
  void Configure(const gz::sim::Entity &_entity,
                 const std::shared_ptr<const sdf::Element> &,
                 gz::sim::EntityComponentManager &_ecm,
                 gz::sim::EventManager &_eventMgr) override
  {
    if (!_ecm.Component<gz::sim::components::Actor>(_entity))
    {
      gzerr << "ActorThermal must be attached to an <actor>." << std::endl;
      return;
    }
    this->entity = _entity;

    // SceneUpdate is emitted in the rendering thread right after RenderUtil
    // updated the scene, before sensors render.
    this->sceneConn = _eventMgr.Connect<gz::sim::events::SceneUpdate>(
        std::bind(&ActorThermal::OnSceneUpdate, this));
    this->teardownConn = _eventMgr.Connect<gz::sim::events::RenderTeardown>(
        std::bind(&ActorThermal::OnTeardown, this));
  }

  // Simulation thread: read the value the Thermal system wrote.
  void PreUpdate(const gz::sim::UpdateInfo &,
                 gz::sim::EntityComponentManager &_ecm) override
  {
    if (this->entity == gz::sim::kNullEntity)
      return;
    auto temp = _ecm.Component<gz::sim::components::Temperature>(this->entity);
    std::lock_guard<std::mutex> lock(this->mutex);
    this->kelvin = temp ? static_cast<float>(temp->Data().Kelvin()) : -1.0f;
  }

private:
  // Rendering thread: copy the temperature to the actor's visual.
  void OnSceneUpdate()
  {
    float k;
    {
      std::lock_guard<std::mutex> lock(this->mutex);
      k = this->kelvin;
    }
    if (k < 0.0f)
      return;

    if (!this->visual)
    {
      this->visual = this->FindVisual();
      if (!this->visual)
        return;  // actor not created in the scene yet, try next update
      gzmsg << "ActorThermal: [" << this->visual->Name() << "] -> " << k
            << " K" << std::endl;
    }
    // Same key/type RenderUtil uses for <visual> temperatures.
    this->visual->SetUserData("temperature", k);
  }

  // Breadth-first search for the visual whose "gazebo-entity" is our actor
  // (same approach as gz-sim's ShaderParam system).
  gz::rendering::VisualPtr FindVisual()
  {
    if (!this->scene)
      this->scene = gz::rendering::sceneFromFirstRenderEngine();
    if (!this->scene)
      return nullptr;

    std::list<gz::rendering::NodePtr> nodes{this->scene->RootVisual()};
    while (!nodes.empty())
    {
      auto n = nodes.front();
      nodes.pop_front();
      if (!n)
        continue;
      if (n->HasUserData("gazebo-entity"))
      {
        auto v = n->UserData("gazebo-entity");
        const uint64_t *id = std::get_if<uint64_t>(&v);
        if (id && *id == this->entity)
          return std::dynamic_pointer_cast<gz::rendering::Visual>(n);
      }
      for (unsigned int i = 0; i < n->ChildCount(); ++i)
        nodes.push_back(n->ChildByIndex(i));
    }
    return nullptr;
  }

  void OnTeardown()
  {
    this->visual.reset();
    this->scene.reset();
  }

  gz::sim::Entity entity{gz::sim::kNullEntity};
  float kelvin{-1.0f};
  std::mutex mutex;
  gz::rendering::ScenePtr scene;
  gz::rendering::VisualPtr visual;
  gz::common::ConnectionPtr sceneConn;
  gz::common::ConnectionPtr teardownConn;
};
}  // namespace itmr

GZ_ADD_PLUGIN(itmr::ActorThermal,
              gz::sim::System,
              itmr::ActorThermal::ISystemConfigure,
              itmr::ActorThermal::ISystemPreUpdate)
GZ_ADD_PLUGIN_ALIAS(itmr::ActorThermal, "itmr::ActorThermal")
