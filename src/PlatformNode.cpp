#include "PlatformNode.hpp"

#include <cstdio>

#include "gloo/Material.hpp"
#include "gloo/external.hpp"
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

void PlatformNode::DrawRuler(float start_x, float current_x) const {
  const float left = 40.f;
  const float right = 1400.f;
  const float ground_y = 160.f;
  const float major = 100.f;
  const float minor = 50.f;

  ImVec2 display = ImGui::GetIO().DisplaySize;
  // World y grows up. ImGui y grows down, and one window pixel is one world
  // unit, so the top of the platform is this far from the top of the window.
  float top = display.y - ground_y;
  ImDrawList* draw = ImGui::GetForegroundDrawList();
  const ImU32 tick = IM_COL32(210, 214, 220, 255);
  const ImU32 tick_dim = IM_COL32(150, 154, 162, 255);
  const ImU32 label = IM_COL32(235, 237, 240, 255);
  const ImU32 here = IM_COL32(255, 196, 64, 255);

  for (int x = static_cast<int>(left); x <= static_cast<int>(right); x += static_cast<int>(minor)) {
    bool is_major = ((x - static_cast<int>(left)) % static_cast<int>(major)) == 0;
    float length = is_major ? 16.f : 8.f;
    float fx = static_cast<float>(x);
    draw->AddLine(ImVec2(fx, top), ImVec2(fx, top + length),
                  is_major ? tick : tick_dim, is_major ? 2.f : 1.f);
    if (!is_major) continue;
    int distance = static_cast<int>(fx - start_x + (fx >= start_x ? 0.5f : -0.5f));
    char text[16];
    std::snprintf(text, sizeof(text), "%d", distance);
    draw->AddText(ImVec2(fx - 12.f, top + 18.f), label, text);
  }

  float marker = current_x < left ? left : (current_x > right ? right : current_x);
  draw->AddLine(ImVec2(marker, top - 28.f), ImVec2(marker, top + 16.f), here, 2.f);
  draw->AddTriangleFilled(ImVec2(marker - 6.f, top - 28.f),
                          ImVec2(marker + 6.f, top - 28.f),
                          ImVec2(marker, top - 16.f), here);
  char traveled[32];
  std::snprintf(traveled, sizeof(traveled), "%.0f px", current_x - start_x);
  draw->AddText(ImVec2(marker + 8.f, top - 44.f), here, traveled);
}
}  // namespace GLOO
