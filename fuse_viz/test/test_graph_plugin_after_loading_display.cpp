/*
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2026, Clearpath Robotics
 *  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *   * Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *   * Neither the name of the copyright holder nor the names of its
 *     contributors may be used to endorse or promote products derived
 *     from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 *  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 *  COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 */
#include <class_loader/class_loader.hpp>
#include <fuse_core/graph.h>
#include <pluginlib/class_loader.h>

#include <gtest/gtest.h>

/*
 * rviz loads display plugin libraries, like this one, through a class_loader. Any plugin library that libfuse_viz.so
 * depends on is loaded along with it, and the plugin factories it registers then belong to rviz's display loader, so
 * other loaders can't use them. fuse_core::GraphDeserializer, used by the SerializedGraph display, creates the graph
 * with pluginlib, so libfuse_viz.so must not depend on the graph plugin libraries, e.g. libfuse_graphs.so.
 *
 * For the same reason, this test executable must not link any fuse plugin library either.
 */
TEST(SerializedGraphDisplay, GraphPluginIsAvailableAfterLoadingTheDisplayLibrary)
{
  // Like rviz's display plugin loader
  class_loader::ClassLoader display_library(FUSE_VIZ_LIBRARY);
  ASSERT_TRUE(display_library.isLibraryLoaded());

  // Like fuse_core::GraphDeserializer
  pluginlib::ClassLoader<fuse_core::Graph> graph_loader("fuse_core", "fuse_core::Graph");
  try
  {
    const auto graph = graph_loader.createUniqueInstance("fuse_graphs::HashGraph");
    EXPECT_NE(nullptr, graph);
  }
  catch (const pluginlib::PluginlibException& e)
  {
    FAIL() << e.what();
  }
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
