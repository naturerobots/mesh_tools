#ifndef RVIZ_MESH_TOOLS_PLUGINS__MESSAGE_FILTERS_COMPAT_HPP_
#define RVIZ_MESH_TOOLS_PLUGINS__MESSAGE_FILTERS_COMPAT_HPP_

#include <string>
#include <type_traits>
#include <utility>

#include <rclcpp/rclcpp.hpp>

namespace rviz_mesh_tools_plugins
{
namespace message_filters_compat
{

namespace detail
{

// true if SubscriberT::subscribe(node, topic, rclcpp::QoS) exists (message_filters >= Kilted)
template<typename SubscriberT, typename NodeT, typename = void>
struct HasQosSubscribe : std::false_type {};

template<typename SubscriberT, typename NodeT>
struct HasQosSubscribe<SubscriberT, NodeT, std::void_t<decltype(
  std::declval<SubscriberT &>().subscribe(
    std::declval<NodeT>(), std::declval<const std::string &>(), std::declval<const rclcpp::QoS &>()))>>
  : std::true_type {};

}  // namespace detail

/**
 * @brief Subscribe a message_filters::Subscriber with an rclcpp::QoS.
 *
 * Up to Jazzy, message_filters::Subscriber::subscribe only accepts an rmw_qos_profile_t.
 * Newer versions (Lyrical) only accept an rclcpp::QoS.
 */
template<typename SubscriberT, typename NodeT>
void subscribe(
  SubscriberT & subscriber,
  NodeT && node,
  const std::string & topic,
  const rclcpp::QoS & qos)
{
  if constexpr (detail::HasQosSubscribe<SubscriberT, NodeT>::value) {
    subscriber.subscribe(std::forward<NodeT>(node), topic, qos);
  } else {
    subscriber.subscribe(std::forward<NodeT>(node), topic, qos.get_rmw_qos_profile());
  }
}

}  // namespace message_filters_compat
}  // namespace rviz_mesh_tools_plugins

#endif  // RVIZ_MESH_TOOLS_PLUGINS__MESSAGE_FILTERS_COMPAT_HPP_
