#include "teleop_action/retargeting_factory.hpp"

#include <stdexcept>

#include "algorithms/dex_retargeting_adapter.hpp"
#include "algorithms/dex_retargeting_one_euro_adapter.hpp"
#include "algorithms/null_retargeting_adapter.hpp"

namespace teleop_action
{

std::vector<std::string> available_retargeting_adapters()
{
  return {"dex_retargeting", "dex_retargeting_one_euro", "null"};
}

std::unique_ptr<IRetargetingAdapter> create_retargeting_adapter(
  const std::string & adapter_type)
{
  if (adapter_type == "dex_retargeting") {
    return std::make_unique<DexRetargetingAdapter>();
  }
  if (adapter_type == "dex_retargeting_one_euro") {
    return std::make_unique<DexRetargetingOneEuroAdapter>();
  }
  if (adapter_type == "null") {
    return std::make_unique<NullRetargetingAdapter>();
  }

  std::string supported;
  const auto adapters = available_retargeting_adapters();
  for (std::size_t i = 0; i < adapters.size(); ++i) {
    if (i > 0) {
      supported += ", ";
    }
    supported += "'" + adapters[i] + "'";
  }
  throw std::invalid_argument(
    "Unsupported retargeting_adapter: '" + adapter_type +
    "' (supported: " + supported + ")");
}

}  // namespace teleop_action
