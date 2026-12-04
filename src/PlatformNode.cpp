#include "PlatformNode.hpp"

#include "gloo/Material.hpp"
#include "gloo/utils.hpp"
#include "gloo/components/MaterialComponent.hpp"
#include "gloo/components/RenderingComponent.hpp"
#include "gloo/components/ShadingComponent.hpp"
#include "gloo/debug/PrimitiveFactory.hpp"
#include "gloo/shaders/PhongShader.hpp"

namespace GLOO {
PlatformNode::PlatformNode(float ground_y) : SceneNode() {
  const float left = 40.f;
  const float right = 1400.f;
  const float thickness = 64.f;

  auto shader = std::make_shared<PhongShader>();
  auto material = std::make_shared<Material>(glm::vec3(0.32f, 0.34f, 0.38f),
                                             glm::vec3(0.32f, 0.34f, 0.38f),
                                             glm::vec3(0.08f), 8.f);

  auto quad = make_unique<SceneNode>();
  quad->CreateComponent<ShadingComponent>(shader);
  quad->CreateComponent<RenderingComponent>(PrimitiveFactory::CreateQuad());
  quad->CreateComponent<MaterialComponent>(material);
  // Quad mesh spans [-1, 1]. Sit it just behind the figure so the feet draw
  // on top of the ground where they overlap.
  quad->GetTransform().SetPosition(
      glm::vec3(0.5f * (left + right), ground_y - 0.5f * thickness, -20.f));
  quad->GetTransform().SetScale(
      glm::vec3(0.5f * (right - left), 0.5f * thickness, 1.f));
  AddChild(std::move(quad));
}
}  // namespace GLOO
