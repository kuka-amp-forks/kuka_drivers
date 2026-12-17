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

#include "hardware_interface/system_interface.hpp"
#include "pluginlib/class_loader.hpp"

// No robot, no network: a class name that resolves to a non-null instance
// proves the plugin's ament_index/plugin XML is exported and its symbols
// link, independent of whether it ever runs.

TEST(PluginLoading, mxa_rsi_hardware_interface_loads_by_the_class_the_cell_commissions)
{
  pluginlib::ClassLoader<hardware_interface::SystemInterface> loader(
    "hardware_interface", "hardware_interface::SystemInterface");
  EXPECT_NE(loader.createUniqueInstance("kuka_rsi_driver::KukaMxaRsiHardwareInterface"), nullptr);
}
