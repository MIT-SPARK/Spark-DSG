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
#include <fstream>
#include <nlohmann/json.hpp>

#include "spark_dsg/mesh.h"
#include "spark_dsg/node_attributes.h"
#include "spark_dsg/node_symbol.h"
#include "spark_dsg/scene_graph.h"
#include "spark_dsg/serialization/file_io.h"
#include "spark_dsg/serialization/graph_binary_serialization.h"
#include "spark_dsg/serialization/graph_json_serialization.h"
#include "spark_dsg/serialization/versioning.h"
#include "spark_dsg_tests/temp_file.h"

namespace spark_dsg::io {

namespace {

std::filesystem::path connectedGraphPath() {
  return std::filesystem::path(__FILE__).parent_path().parent_path() /
         "resources/mesh_connections_v120.json";
}

nlohmann::json connectedGraphRecord() {
  std::ifstream stream(connectedGraphPath());
  return nlohmann::json::parse(stream);
}

}  // namespace

TEST(FileIoTests, UpgradesConnectedGeometry) {
  const auto graph = SceneGraph::load(connectedGraphPath());
  const auto& surface = graph->getNode(1).attributes<Place2dNodeAttributes>();
  ASSERT_EQ(surface.points.size(), 2u);
  EXPECT_TRUE(surface.points[0].isApprox(Eigen::Vector3f(11, 21, 30)));
  EXPECT_TRUE(surface.points[1].isApprox(Eigen::Vector3f(12, 20, 30)));
  EXPECT_EQ(surface.mesh_connections, (std::list<size_t>{1, 2}));
  EXPECT_EQ(surface.boundary_connections, (std::vector<size_t>{0, 1}));
  EXPECT_EQ(surface.num_support_points, 2u);
  ASSERT_EQ(surface.boundary.size(), 4u);
  EXPECT_TRUE(surface.boundary.front().isApprox(Eigen::Vector3d(10, 20, 30)));
  const auto& object = graph->getNode(0).attributes<ObjectNodeAttributes>();
  ASSERT_EQ(object.mesh.numVertices(), 2u);
  EXPECT_TRUE(object.mesh.pos(0).isApprox(Eigen::Vector3f(0, -2, 0), 1e-5));
  EXPECT_TRUE(object.mesh.pos(1).isApprox(Eigen::Vector3f(1, 0, 0), 1e-5));
  EXPECT_EQ(object.mesh.color(0), Color(12, 22, 32));
  EXPECT_EQ(object.mesh.color(1), Color(10, 20, 30));
  EXPECT_EQ(object.mesh.timestamp(0), 102u);
  EXPECT_EQ(object.mesh.label(0), 202u);
  EXPECT_EQ(object.mesh.firstSeenTimestamp(0), 302u);
  EXPECT_EQ(object.mesh_connections, (std::list<size_t>{2, 0}));
}

TEST(FileIoTests, UpgradesConnectedBinary) {
  // Read the legacy attributes without the file loader's geometry upgrade.
  const auto graph = readGraph(connectedGraphRecord());
  TempFile file;
  const auto path = file.path + ".sparkdsg";
  {
    FileHeader header;
    header.version = Version(1, 2, 0);
    GlobalInfo::ScopedInfo info(header);
    const auto header_buffer = header.serializeToBinary();
    std::vector<uint8_t> graph_buffer;
    writeGraph(*graph, graph_buffer, true);
    std::ofstream stream(path, std::ios::binary);
    stream.write(reinterpret_cast<const char*>(header_buffer.data()),
                 header_buffer.size());
    stream.write(reinterpret_cast<const char*>(graph_buffer.data()),
                 graph_buffer.size());
  }

  const auto restored = SceneGraph::load(path);
  const auto& surface = restored->getNode(1).attributes<Place2dNodeAttributes>();
  ASSERT_EQ(surface.points.size(), 2u);
  EXPECT_TRUE(surface.points.front().isApprox(Eigen::Vector3f(11, 21, 30)));
  const auto& object = restored->getNode(0).attributes<ObjectNodeAttributes>();
  ASSERT_EQ(object.mesh.numVertices(), 2u);
  EXPECT_TRUE(object.mesh.pos(0).isApprox(Eigen::Vector3f(0, -2, 0), 1e-5));
}

TEST(FileIoTests, KeepsMeshlessConnections) {
  auto record = connectedGraphRecord();
  record.erase("mesh");
  TempFile file;
  const auto path = file.path + ".json";
  {
    std::ofstream stream(path);
    stream << record;
  }

  const auto graph = SceneGraph::load(path);
  const auto& surface = graph->getNode(1).attributes<Place2dNodeAttributes>();
  EXPECT_TRUE(surface.points.empty());
  EXPECT_EQ(surface.mesh_connections, (std::list<size_t>{1, 2}));
  const auto& object = graph->getNode(0).attributes<ObjectNodeAttributes>();
  EXPECT_EQ(object.mesh.numVertices(), 0u);
  EXPECT_EQ(object.mesh_connections, (std::list<size_t>{2, 0}));
}

TEST(FileIoTests, PreservesOwnedGeometry) {
  const auto graph = SceneGraph::load(connectedGraphPath());
  const auto surface = graph->getNode(1).attributes().clone();
  const auto object = graph->getNode(0).attributes().clone();
  graph->mesh()->setPos(0, {100, 200, 300});
  graph->mesh()->setPos(1, {400, 500, 600});
  TempFile file;
  const auto path = file.path + ".sparkdsg";
  graph->save(path, true);
  const auto restored = SceneGraph::load(path);
  EXPECT_EQ(restored->getNode(1).attributes(), *surface);
  EXPECT_EQ(restored->getNode(0).attributes(), *object);
}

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
