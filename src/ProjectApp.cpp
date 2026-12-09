#include "ProjectApp.hpp"

#include "gloo/components/CameraComponent.hpp"
#include "gloo/components/LightComponent.hpp"
#include "gloo/lights/AmbientLight.hpp"
#include "gloo/lights/DirectionalLight.hpp"
#include "gloo/utils.hpp"

#include "AxesNode.hpp"
#include "OrthoCameraNode.hpp"
#include "PlatformNode.hpp"
#include "StickFigureNode.hpp"

namespace GLOO {
ProjectApp::ProjectApp(const std::string& app_name, glm::ivec2 window_size)
    : Application(app_name, window_size),
      camera_(nullptr),
      figure_(nullptr),
      platform_(nullptr) {
}

void ProjectApp::SetupScene() {
  SceneNode& root = scene_->GetRootNode();

  auto camera_node = make_unique<OrthoCameraNode>();
  camera_ = camera_node.get();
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
  auto platform = make_unique<PlatformNode>(ground_y);
  platform_ = platform.get();
  root.AddChild(std::move(platform));

  // Press A to show the world axes. +X is red, +Y is green, +Z is blue
  // and points at the camera.
  auto axes = make_unique<AxesNode>('A');
  axes->GetTransform().SetPosition(glm::vec3(640.f, 460.f, 0.f));
  root.AddChild(std::move(axes));

  auto figure = make_unique<StickFigureNode>(ground_y, 880.f, platform_->GetLeft(),
                                             platform_->GetRight());
  figure->SetView(camera_);
  figure_ = figure.get();
  root.AddChild(std::move(figure));
}

void ProjectApp::DrawGUI() {
  ImGui::SetNextWindowPos(ImVec2(8.f, 8.f), ImGuiCond_FirstUseEver);
  ImGui::SetNextWindowSize(ImVec2(250.f, 700.f), ImGuiCond_FirstUseEver);

  bool modified = false;
  if (figure_->IsGameOver() && figure_->GameOverFlashOn()) {
    ImDrawList* draw = ImGui::GetForegroundDrawList();
    ImFont* font = ImGui::GetFont();
    const char* text = "GAME OVER";
    const float font_size = 72.f;
    ImVec2 display = ImGui::GetIO().DisplaySize;
    ImVec2 text_size = font->CalcTextSizeA(font_size, 10000.f, 0.f, text);
    ImVec2 pos((display.x - text_size.x) * 0.5f, display.y * 0.32f);
    draw->AddText(font, font_size, pos, IM_COL32(220, 30, 40, 255), text);
  }
  ImGui::Begin("Control Panel");
  if (figure_->IsGameOver() && figure_->GameOverFlashOn()) {
    ImGui::TextColored(ImVec4(0.9f, 0.15f, 0.15f, 1.f), "GAME OVER");
  }
  ImGui::TextWrapped(
      "Darker red segments are heavier. The white ball is the center of mass. "
      "Only the legs are posed. The torso, head, and hands sway on their own.");
  float sim_scale = figure_->GetSimScale();
  if (ImGui::SliderFloat("Simulation time", &sim_scale, 0.05f, 2.f, "%.2f")) {
    figure_->SetSimScale(sim_scale);
  }
  float friction = figure_->GetFriction();
  if (ImGui::SliderFloat("Friction", &friction, 0.f, 1.5f, "%.2f")) {
    figure_->SetFriction(friction);
  }
  float damping = figure_->GetDamping();
  if (ImGui::SliderFloat("Damping", &damping, 0.f, 3.f, "%.2f")) {
    figure_->SetDamping(damping);
  }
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
  const StickFigureNode::SolveReport& solved = figure_->GetSolveReport();
  if (solved.valid) {
    ImGui::Separator();
    ImGui::Text("Limb  %s", solved.limb.c_str());
    ImGui::Text("Click  (%.0f, %.0f)", solved.click_x, solved.click_y);
    ImGui::Text("End error  %.2f px", solved.error);
    ImGui::Text("Iterations  %d", solved.iterations);
    ImGui::Text("Time  %.3f ms", solved.milliseconds);
  }
  const float kToDeg = 180.f / kPi;
  for (size_t i = 0; i < figure_->GetControlCount(); i++) {
    ImGui::Separator();
    ImGui::Text("%s", figure_->GetControlName(i).c_str());
    ImGui::PushID(static_cast<int>(i));
    EulerAngle& angle = figure_->GetControlAngle(i);
    const AngleLimit& limit = figure_->GetControlLimit(i);
    float* values[3] = {&angle.rx, &angle.ry, &angle.rz};
    float lows[3] = {limit.rx_min, limit.ry_min, limit.rz_min};
    float highs[3] = {limit.rx_max, limit.ry_max, limit.rz_max};
    for (int axis = 0; axis < 3; ++axis) {
      if (highs[axis] - lows[axis] < 1e-4f) continue;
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

  platform_->DrawRuler(figure_->GetRootX() - figure_->GetTravelDistance(),
                       figure_->GetRootX(), camera_->GetOriginX());
}
}  // namespace GLOO
