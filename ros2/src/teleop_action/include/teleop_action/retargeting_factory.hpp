#ifndef TELEOP_ACTION__RETARGETING_FACTORY_HPP_
#define TELEOP_ACTION__RETARGETING_FACTORY_HPP_

#include <memory>
#include <string>
#include <vector>

#include "teleop_action/retargeting_adapter.hpp"

namespace teleop_action
{

std::unique_ptr<IRetargetingAdapter> create_retargeting_adapter(
  const std::string & adapter_type);

std::vector<std::string> available_retargeting_adapters();

}  // namespace teleop_action

#endif  // TELEOP_ACTION__RETARGETING_FACTORY_HPP_
