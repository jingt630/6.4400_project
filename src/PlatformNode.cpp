#include "PlatformNode.hpp"

#include <cmath>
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
PlatformNode::PlatformNode(float ground_y)
    : SceneNode(), ground_y_(ground_y), left_(-2000.f), right_(10000.f) {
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
      glm::vec3(0.5f * (left_ + right_), ground_y - 0.5f * thickness, -20.f));
  quad->GetTransform().SetScale(
      glm::vec3(0.5f * (right_ - left_), 0.5f * thickness, 1.f));
  AddChild(std::move(quad));
}

void PlatformNode::DrawRuler(float start_x, float current_x,
                             float view_origin) const {
  const float major = 100.f;
  const float minor = 50.f;

  ImVec2 display = ImGui::GetIO().DisplaySize;
  // World y grows up. ImGui y grows down, and one window pixel is one world
  // unit, so the top of the platform is this far from the top of the window.
  float top = display.y - ground_y_;
  ImDrawList* draw = ImGui::GetForegroundDrawList();
  const ImU32 tick = IM_COL32(210, 214, 220, 255);
  const ImU32 tick_dim = IM_COL32(150, 154, 162, 255);
  const ImU32 label = IM_COL32(235, 237, 240, 255);
  const ImU32 here = IM_COL32(255, 196, 64, 255);

  float view_right = view_origin + display.x;
  int first = static_cast<int>(std::ceil((view_origin - minor) / minor) * minor);
  int last = static_cast<int>(view_right + minor);
  if (first < static_cast<int>(left_)) first = static_cast<int>(left_);
  if (last > static_cast<int>(right_)) last = static_cast<int>(right_);
  for (int x = first; x <= last; x += static_cast<int>(minor)) {
    bool is_major =
        ((x - static_cast<int>(left_)) % static_cast<int>(major)) == 0;
    float length = is_major ? 16.f : 8.f;
    float screen_x = static_cast<float>(x) - view_origin;
    draw->AddLine(ImVec2(screen_x, top), ImVec2(screen_x, top + length),
                  is_major ? tick : tick_dim, is_major ? 2.f : 1.f);
    if (!is_major) continue;
    float fx = static_cast<float>(x);
    int distance = static_cast<int>(fx - start_x + (fx >= start_x ? 0.5f : -0.5f));
    char text[16];
    std::snprintf(text, sizeof(text), "%d", distance);
    draw->AddText(ImVec2(screen_x - 12.f, top + 18.f), label, text);
  }

  float marker = current_x < left_ ? left_ : (current_x > right_ ? right_ : current_x);
  marker -= view_origin;
  draw->AddLine(ImVec2(marker, top - 28.f), ImVec2(marker, top + 16.f), here, 2.f);
  draw->AddTriangleFilled(ImVec2(marker - 6.f, top - 28.f),
                          ImVec2(marker + 6.f, top - 28.f),
                          ImVec2(marker, top - 16.f), here);
  char traveled[32];
  std::snprintf(traveled, sizeof(traveled), "%.0f px", current_x - start_x);
  draw->AddText(ImVec2(marker + 8.f, top - 44.f), here, traveled);
}
}  // namespace GLOO
