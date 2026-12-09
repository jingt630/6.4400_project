#ifndef PROJECT_APP_H_
#define PROJECT_APP_H_

#include "gloo/Application.hpp"

namespace GLOO {
class OrthoCameraNode;
class PlatformNode;
class StickFigureNode;

class ProjectApp : public Application {
 public:
  ProjectApp(const std::string& app_name, glm::ivec2 window_size);
  void SetupScene() override;

 protected:
  void DrawGUI() override;

 private:
  OrthoCameraNode* camera_;
  StickFigureNode* figure_;
  PlatformNode* platform_;
};
}  // namespace GLOO

#endif
