#include "ltr/ltr_node.hpp"
#include <rclcpp_components/register_node_macro.hpp>

// Registers ltr::LtrNode as a component plugin.
// The factory will call LtrNode(const rclcpp::NodeOptions&).
RCLCPP_COMPONENTS_REGISTER_NODE(ltr::LtrNode)