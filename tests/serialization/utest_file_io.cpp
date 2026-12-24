/* -----------------------------------------------------------------------------
 * Copyright 2022 Massachusetts Institute of Technology.
 * All Rights Reserved
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 *  1. Redistributions of source code must retain the above copyright notice,
 *     this list of conditions and the following disclaimer.
 *
 *  2. Redistributions in binary form must reproduce the above copyright notice,
 *     this list of conditions and the following disclaimer in the documentation
 *     and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND
 * ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
 * WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 *
 * Research was sponsored by the United States Air Force Research Laboratory and
 * the United States Air Force Artificial Intelligence Accelerator and was
 * accomplished under Cooperative Agreement Number FA8750-19-2-1000. The views
 * and conclusions contained in this document are those of the authors and should
 * not be interpreted as representing the official policies, either expressed or
 * implied, of the United States Air Force or the U.S. Government. The U.S.
 * Government is authorized to reproduce and distribute reprints for Government
 * purposes notwithstanding any copyright notation herein.
 * -------------------------------------------------------------------------- */
#include <gtest/gtest.h>

#include <filesystem>

#include "spark_dsg/mesh.h"
#include "spark_dsg/node_attributes.h"
#include "spark_dsg/node_symbol.h"
#include "spark_dsg/scene_graph.h"
#include "spark_dsg/serialization/file_io.h"
#include "spark_dsg/serialization/versioning.h"
#include "spark_dsg_tests/temp_file.h"

namespace spark_dsg::io {

TEST(FileIoTests, FileIdentifierString) {
  // Make sure that if someone changes the identifier string, at least the utests fail.
  EXPECT_EQ(FileHeader::IDENTIFIER_STRING, "SPARK_DSG");
}

TEST(FileIoTests, FileTypeIdentification) {
  EXPECT_EQ(identifyFileType("some/path/test.json"), FileType::JSON);
  EXPECT_EQ(identifyFileType("some/path/test.sparkdsg"), FileType::BINARY);
  EXPECT_EQ(identifyFileType("some/path/test"), FileType::NONE);
  EXPECT_EQ(identifyFileType("some/path/test.txt"), FileType::UNKNOWN);
}

TEST(FileIoTests, VersionSerialization) {
  FileHeader header;
  header.version.major = 1;
  header.version.minor = 2;
  header.version.patch = 3;
  const auto buffer = header.serializeToBinary();

  // Check deserialization.
  const auto result = FileHeader::deserializeFromBinary(buffer);
  ASSERT_TRUE(result.has_value());
  EXPECT_EQ(header.version, result->version);

  // Check deserialization with invalid buffer.
  const std::vector<uint8_t> short_buffer = {0, 1, 2, 3};
  EXPECT_FALSE(FileHeader::deserializeFromBinary(short_buffer).has_value());

  std::vector<uint8_t> random_buffer = buffer;
  random_buffer[7] = 7;
  EXPECT_FALSE(FileHeader::deserializeFromBinary(random_buffer).has_value());
}

void testSaveLoad(const std::string& file_name) {
  SceneGraph graph;
  graph.emplaceNode(2, "p0"_id, std::make_unique<NodeAttributes>());
  graph.setMesh(std::make_shared<Mesh>());
  graph.save(file_name);
  auto other = SceneGraph::load(file_name);

  EXPECT_EQ(graph.numNodes(), other->numNodes());
  EXPECT_EQ(graph.numLayers(), other->numLayers());
  EXPECT_EQ(graph.hasMesh(), other->hasMesh());
}

TEST(FileIoTests, LoadsLegacyObjectGeometry) {
  // Saved with Spark-DSG 1.2.0: an empty object and a Khronos colored triangle.
  const auto path = std::filesystem::path(__FILE__).parent_path().parent_path() /
                    "resources/object_geometry_v120.sparkdsg";
  const auto graph = SceneGraph::load(path);
  ASSERT_NE(graph, nullptr);
  ASSERT_EQ(graph->numNodes(), 2u);
  EXPECT_TRUE(graph->getNode(0).attributes<ObjectNodeAttributes>().mesh.empty());
  const auto& attrs = graph->getNode(1).attributes<KhronosObjectAttributes>();
  ASSERT_EQ(attrs.mesh.numVertices(), 3u);
  ASSERT_EQ(attrs.mesh.numFaces(), 1u);
  EXPECT_TRUE(attrs.mesh.pos(1).isApprox(Eigen::Vector3f::UnitX()));
  EXPECT_TRUE(attrs.mesh.pos(2).isApprox(Eigen::Vector3f::UnitY()));
  EXPECT_EQ(attrs.mesh.face(0), (Mesh::Face{0, 1, 2}));
  EXPECT_EQ(attrs.mesh.color(0), Color(255, 0, 0));
}

TEST(FileIoTests, LoadsLegacySurfacePlace) {
  // Uses the 1.2.1 layout: a square surface without support count or size bound.
  const auto path = std::filesystem::path(__FILE__).parent_path().parent_path() /
                    "resources/surface_place_v121.sparkdsg";
  const auto graph = SceneGraph::load(path);
  ASSERT_NE(graph, nullptr);
  ASSERT_EQ(graph->numNodes(), 1u);
  const auto& attrs = graph->getNode(2).attributes<Place2dNodeAttributes>();
  EXPECT_EQ(attrs.boundary.size(), 4u);
  EXPECT_TRUE(attrs.position.isApprox(Eigen::Vector3d(0.5, 0.5, 0)));
  EXPECT_TRUE(attrs.points.empty());
  EXPECT_FALSE(attrs.num_support_points.has_value());
  EXPECT_FALSE(attrs.max_extent.has_value());
}

TEST(FileIoTests, SaveLoadJson) {
  TempFile tmp_file;
  const std::string file_name = tmp_file.path + ".json";
  testSaveLoad(file_name);
}

TEST(FileIoTests, SaveLoadBinary) {
  TempFile tmp_file;
  const std::string file_name = tmp_file.path + ".sparkdsg";
  testSaveLoad(file_name);
}

}  // namespace spark_dsg::io
