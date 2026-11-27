// Copyright (c) 2026 Naoki Takahashi
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
// SOFTWARE.

#ifndef SERVER_CANDIDATES_HPP_
#define SERVER_CANDIDATES_HPP_

#include <string>
#include <QHBoxLayout>

class QComboBox;
class QPushButton;
namespace rclcpp
{
class Node;
}  // namespace rclcpp
namespace nav_waypoint_rviz_plugin
{
// Shared widget construction; each panel configures and connects its own actions.
struct ServerConnectionRow : QHBoxLayout
{
  ServerConnectionRow(
    QWidget * parent, const QString & default_server, const QString & connect_label);
  QComboBox * const server;
  QPushButton * const refresh_button;
  QPushButton * const connect_button;
};

void refreshServerCandidates(
  QComboBox & selector, const rclcpp::Node & node,
  const std::string & topic_suffix, const std::string & message_type);
}  // namespace nav_waypoint_rviz_plugin
#endif  // SERVER_CANDIDATES_HPP_
