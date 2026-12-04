#include "ProjectApp.hpp"

#include "gloo/components/CameraComponent.hpp"
#include "gloo/components/LightComponent.hpp"
#include "gloo/lights/AmbientLight.hpp"
#include "gloo/lights/DirectionalLight.hpp"
#include "gloo/utils.hpp"

#include "OrthoCameraNode.hpp"
#include "PlatformNode.hpp"
#include "StickFigureNode.hpp"

namespace GLOO {
ProjectApp::ProjectApp(const std::string& app_name, glm::ivec2 window_size)
    : Application(app_name, window_size), figure_(nullptr) {
}

void ProjectApp::SetupScene() {
  SceneNode& root = scene_->GetRootNode();

  auto camera_node = make_unique<OrthoCameraNode>();
  scene_->ActivateCamera(camera_node->GetComponentPtr<CameraComponent>());
  root.AddChild(std::move(camera_node));

  auto ambient_light = std::make_shared<AmbientLight>();
  ambient_light->SetAmbientColor(glm::vec3(0.32f));
  root.CreateComponent<LightComponent>(ambient_light);

  auto sun_light = std::make_shared<DirectionalLight>();
  sun_light->SetDiffuseColor(glm::vec3(0.8f, 0.8f, 0.8f));
  sun_light->SetSpecularColor(glm::vec3(0.3f, 0.3f, 0.3f));
  sun_light->SetDirection(glm::vec3(0.15f, -0.3f, -1.f));
  auto sun_light_node = make_unique<SceneNode>();
  sun_light_node->CreateComponent<LightComponent>(sun_light);
  root.AddChild(std::move(sun_light_node));

  const float ground_y = 160.f;
  root.AddChild(make_unique<PlatformNode>(ground_y));

  auto figure = make_unique<StickFigureNode>(ground_y, 880.f);
  figure_ = figure.get();
  root.AddChild(std::move(figure));
}

void ProjectApp::DrawGUI() {
  ImGui::SetNextWindowPos(ImVec2(8.f, 8.f), ImGuiCond_FirstUseEver);
  ImGui::SetNextWindowSize(ImVec2(250.f, 700.f), ImGuiCond_FirstUseEver);

  bool modified = false;
  ImGui::Begin("Control Panel");
  ImGui::Text("Standing pose");
  if (ImGui::RadioButton("Facing camera", figure_->IsFacingCamera())) {
    figure_->SetFacingCamera(true);
  }
  if (ImGui::RadioButton("Facing right", !figure_->IsFacingCamera())) {
    figure_->SetFacingCamera(false);
  }
  if (ImGui::Button("Reset to T-pose")) {
    figure_->ResetToTPose();
  }
  ImGui::Separator();
  ImGui::TextWrapped(
      "Hold 1, 2, 3, or 4 and click. Each limb only swings toward you "
      "and away from you. Twist and sideways axes stay at 0, so the "
      "arms and legs cannot crumple out from under the body.");
  if (!figure_->GetSolveStatus().empty()) {
    ImGui::TextWrapped("%s", figure_->GetSolveStatus().c_str());
  }
  int held = figure_->HeldLimbNumber();
  const float kToDeg = 180.f / kPi;
  for (size_t i = 0; i < figure_->GetControlCount(); i++) {
    const char* section = figure_->GetControlSection(i);
    if (section != nullptr) {
      ImGui::Separator();
      bool active = held != 0 && section[0] == static_cast<char>('0' + held);
      if (active) {
        ImGui::TextColored(ImVec4(1.f, 0.85f, 0.2f, 1.f), "%s", section);
      } else {
        ImGui::Text("%s", section);
      }
    }
    const char* hierarchy = figure_->GetControlHierarchy(i);
    if (hierarchy != nullptr) {
      ImGui::TextDisabled("%s", hierarchy);
    }
    ImGui::Text("%s", figure_->GetControlName(i).c_str());
    ImGui::PushID(static_cast<int>(i));
    EulerAngle& angle = figure_->GetControlAngle(i);
    const AngleLimit& limit = figure_->GetControlLimit(i);
    float* values[3] = {&angle.rx, &angle.ry, &angle.rz};
    float lows[3] = {limit.rx_min, limit.ry_min, limit.rz_min};
    float highs[3] = {limit.rx_max, limit.ry_max, limit.rz_max};
    for (int axis = 0; axis < 3; ++axis) {
      // A pinned axis has no range. The solver is clamped to the same
      // range, so it cannot move that axis either.
      if (highs[axis] - lows[axis] < 1e-4f) {
        ImGui::TextDisabled("%s   fixed at 0",
                            figure_->GetControlAxisLabel(i, axis));
        continue;
      }
      modified |= ImGui::SliderAngle(figure_->GetControlAxisLabel(i, axis),
                                     values[axis], lows[axis] * kToDeg,
                                     highs[axis] * kToDeg);
    }
    ImGui::PopID();
  }
  ImGui::End();

  if (modified) {
    figure_->ApplyAngles();
  }
}
}  // namespace GLOO
