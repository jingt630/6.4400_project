#ifndef PROJECT_APP_H_
#define PROJECT_APP_H_

#include "gloo/Application.hpp"

namespace GLOO {
class ProjectApp : public Application {
 public:
  ProjectApp(const std::string& app_name, glm::ivec2 window_size);
  void SetupScene() override;
};
}  // namespace GLOO

#endif
