#pragma once

#include <memory>
#include <string>
#include <vector>

#include "gncsim/model/EntityLifecycle.hpp"

namespace gncsim {

class EntityModelRegistry {
 public:
  EntityModelRegistry();
  std::unique_ptr<IEntityModel> create(const EntityConfig& entity, const std::string& frame,
                                       const std::string& tier = "fast",
                                       const GeodeticOrigin& origin = {},
                                       double epoch_time_s = 0.0) const;
  std::vector<EntityModelMetadata> metadata() const;
};

}  // namespace gncsim
