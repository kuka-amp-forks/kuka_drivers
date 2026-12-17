// Copyright 2026 KUKA Hungaria Kft.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <gtest/gtest.h>

#include "controller_interface/controller_interface.hpp"
#include "pluginlib/class_loader.hpp"

// No robot, no network: a class name that resolves to a non-null instance
// proves the plugin's ament_index/plugin XML is exported and its symbols
// link, independent of whether it ever runs.

TEST(PluginLoading, event_broadcaster_loads_by_the_type_controllers_yaml_names)
{
  pluginlib::ClassLoader<controller_interface::ControllerInterface> loader(
    "controller_interface", "controller_interface::ControllerInterface");
  EXPECT_NE(loader.createUniqueInstance("kuka_controllers/EventBroadcaster"), nullptr);
}

TEST(PluginLoading, control_mode_handler_loads_by_the_type_controllers_yaml_names)
{
  pluginlib::ClassLoader<controller_interface::ControllerInterface> loader(
    "controller_interface", "controller_interface::ControllerInterface");
  EXPECT_NE(loader.createUniqueInstance("kuka_controllers/ControlModeHandler"), nullptr);
}

TEST(PluginLoading, kss_message_handler_loads_by_the_type_controllers_yaml_names)
{
  pluginlib::ClassLoader<controller_interface::ControllerInterface> loader(
    "controller_interface", "controller_interface::ControllerInterface");
  EXPECT_NE(loader.createUniqueInstance("kuka_controllers/KssMessageHandler"), nullptr);
}
