// Numeric parameters that accept either 60 or 60.0 from a YAML file, so a
// hand-edited hardware.yaml doesn't fail on a missing decimal point.
#ifndef SCOUT_BASE__PARAM_UTILS_HPP_
#define SCOUT_BASE__PARAM_UTILS_HPP_

#include <cmath>
#include <stdexcept>
#include <string>

#include "rclcpp/rclcpp.hpp"

namespace scout_base
{

inline double asDouble(const rclcpp::ParameterValue & v)
{
  switch (v.get_type()) {
    case rclcpp::ParameterType::PARAMETER_INTEGER: return static_cast<double>(v.get<int64_t>());
    case rclcpp::ParameterType::PARAMETER_DOUBLE: return v.get<double>();
    case rclcpp::ParameterType::PARAMETER_BOOL: return v.get<bool>() ? 1.0 : 0.0;
    default: throw std::invalid_argument("expected a number");
  }
}

inline int64_t asInt(const rclcpp::ParameterValue & v)
{
  switch (v.get_type()) {
    case rclcpp::ParameterType::PARAMETER_INTEGER: return v.get<int64_t>();
    case rclcpp::ParameterType::PARAMETER_DOUBLE: return std::llround(v.get<double>());
    case rclcpp::ParameterType::PARAMETER_BOOL: return v.get<bool>() ? 1 : 0;
    default: throw std::invalid_argument("expected a number");
  }
}

inline rclcpp::ParameterValue declareLoose(
  rclcpp::Node & node, const std::string & name, const rclcpp::ParameterValue & def)
{
  rcl_interfaces::msg::ParameterDescriptor d;
  d.dynamic_typing = true;
  return node.declare_parameter(name, def, d);
}

inline double declareNumber(rclcpp::Node & node, const std::string & name, double def)
{
  return asDouble(declareLoose(node, name, rclcpp::ParameterValue(def)));
}

inline int64_t declareInt(rclcpp::Node & node, const std::string & name, int64_t def)
{
  return asInt(declareLoose(node, name, rclcpp::ParameterValue(def)));
}

}  // namespace scout_base

#endif  // SCOUT_BASE__PARAM_UTILS_HPP_
