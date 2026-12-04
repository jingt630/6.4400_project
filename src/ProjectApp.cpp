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
  ImGui::Separator();
  for (size_t i = 0; i < figure_->GetControlCount(); i++) {
    ImGui::Text("%s", figure_->GetControlName(i).c_str());
    ImGui::PushID(static_cast<int>(i));
    StickFigureNode::EulerAngle& angle = figure_->GetControlAngle(i);
    modified |= ImGui::SliderAngle("x", &angle.rx, -180.f, 180.f);
    modified |= ImGui::SliderAngle("y", &angle.ry, -180.f, 180.f);
    modified |= ImGui::SliderAngle("z", &angle.rz, -180.f, 180.f);
    ImGui::PopID();
  }
  ImGui::End();

  if (modified) {
    figure_->ApplyAngles();
  }
}
}  // namespace GLOO
