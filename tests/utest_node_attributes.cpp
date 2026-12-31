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

#include <typeinfo>

#include "spark_dsg/node_attributes.h"

namespace spark_dsg {

namespace {

Eigen::Isometry3d rigidTransform() {
  auto transform = Eigen::Isometry3d::Identity();
  transform.linear() << 0, -1, 0, 1, 0, 0, 0, 0, 1;
  transform.translation() << 4, 5, 6;
  return transform;
}

Eigen::Matrix3d objectRotation() {
  Eigen::Matrix3d rotation;
  rotation << 1, 0, 0, 0, 0, -1, 0, 1, 0;
  return rotation;
}

Eigen::Matrix3d expectedRotation() {
  Eigen::Matrix3d rotation;
  rotation << 0, 0, 1, 1, 0, 0, 0, 1, 0;
  return rotation;
}

}  // namespace

TEST(NodeAttributes, SemanticNodeAttributes) {
  // by default neither are populated
  SemanticNodeAttributes attrs;
  EXPECT_FALSE(attrs.hasLabel());
  EXPECT_FALSE(attrs.hasFeature());
  // setting a label should only toggle the label method
  attrs.semantic_label = 0;
  EXPECT_TRUE(attrs.hasLabel());
  EXPECT_FALSE(attrs.hasFeature());
  // empty matrices should not be registered
  attrs.semantic_feature = Eigen::MatrixXf(0, 1);
  EXPECT_FALSE(attrs.hasFeature());
  // vectors should be registered
  attrs.semantic_feature = Eigen::MatrixXf(5, 1);
  EXPECT_TRUE(attrs.hasFeature());
  // matrices should be registered
  attrs.semantic_feature = Eigen::MatrixXf(5, 3);
  EXPECT_TRUE(attrs.hasFeature());
}

TEST(NodeAttributes, TransformFromObject) {
  ObjectNodeAttributes source;
  source.position << 1, 2, 3;
  source.bounding_box =
      BoundingBox(Eigen::Vector3f(2, 4, 6), {1, 2, 3}, Eigen::Quaternionf::Identity());
  source.world_R_object = objectRotation();
  source.mesh_connections = {1, 2};
  source.mesh.points = {{-1, 0, 0}, {1, 0, 0}};
  source.mesh.colors = {Color(1, 2, 3), Color(4, 5, 6)};
  source.is_active = true;
  source.semantic_label = 3;
  ObjectNodeAttributes target;
  target.mesh_connections = {7};
  target.is_active = false;
  target.last_update_time_ns = 99;
  target.semantic_label = 12;
  NodeAttributes& attributes = target;
  for (size_t i = 0; i < 2; ++i) {
    attributes.transform(rigidTransform(), &source);
    EXPECT_TRUE(target.position.isApprox(Eigen::Vector3d(2, 6, 9)));
    EXPECT_TRUE(target.bounding_box.world_P_center.isApprox(Eigen::Vector3f(2, 6, 9)));
    EXPECT_TRUE(target.bounding_box.dimensions.isApprox(Eigen::Vector3f(2, 4, 6)));
    EXPECT_TRUE(target.bounding_box.world_R_center.isApprox(
        rigidTransform().rotation().cast<float>()));
    EXPECT_TRUE(target.world_R_object.toRotationMatrix().isApprox(expectedRotation()));
    EXPECT_EQ(target.mesh, source.mesh);
    EXPECT_TRUE(target.bounding_box.pointToWorldFrame(target.mesh.pos(0))
                    .isApprox(Eigen::Vector3f(2, 5, 9)));
    EXPECT_EQ(target.mesh_connections, std::list<size_t>({7}));
    EXPECT_FALSE(target.is_active);
    EXPECT_EQ(target.last_update_time_ns, 99u);
    EXPECT_EQ(target.semantic_label, 12u);
  }

  EXPECT_TRUE(source.position.isApprox(Eigen::Vector3d(1, 2, 3)));
  EXPECT_TRUE(source.bounding_box.world_P_center.isApprox(Eigen::Vector3f(1, 2, 3)));
  EXPECT_TRUE(source.world_R_object.toRotationMatrix().isApprox(objectRotation()));
}

TEST(NodeAttributes, TransformFromAgent) {
  AgentNodeAttributes source;
  source.position << 1, 2, 3;
  source.world_R_body = objectRotation();
  source.external_key = 1;
  AgentNodeAttributes target;
  target.external_key = 2;
  target.transform(rigidTransform(), &source);
  EXPECT_TRUE(target.position.isApprox(Eigen::Vector3d(2, 6, 9)));
  EXPECT_TRUE(target.world_R_body.toRotationMatrix().isApprox(expectedRotation()));
  EXPECT_EQ(target.external_key, 2u);
  EXPECT_TRUE(source.world_R_body.toRotationMatrix().isApprox(objectRotation()));
}

TEST(NodeAttributes, TransformInPlace) {
  ObjectNodeAttributes attrs;
  attrs.position << 1, 2, 3;
  attrs.bounding_box = BoundingBox(Eigen::Vector3f(2, 4, 6), {1, 2, 3});
  attrs.world_R_object = objectRotation();
  attrs.mesh.points = {{-1, 0, 0}, {1, 0, 0}};
  attrs.mesh.colors = {Color(1, 2, 3), Color(4, 5, 6)};
  const auto geometry = attrs.mesh;
  attrs.transform(rigidTransform());
  EXPECT_TRUE(attrs.position.isApprox(Eigen::Vector3d(2, 6, 9)));
  EXPECT_TRUE(attrs.bounding_box.world_P_center.isApprox(Eigen::Vector3f(2, 6, 9)));
  EXPECT_TRUE(attrs.world_R_object.toRotationMatrix().isApprox(expectedRotation()));
  EXPECT_EQ(attrs.mesh, geometry);
  EXPECT_TRUE(attrs.bounding_box.pointToWorldFrame(attrs.mesh.pos(0))
                  .isApprox(Eigen::Vector3f(2, 5, 9)));
}

TEST(NodeAttributes, RejectsIncompatibleSource) {
  ObjectNodeAttributes target;
  target.position << 1, 2, 3;
  const auto original = target.clone();
  const SemanticNodeAttributes source;
  EXPECT_THROW(target.transform(rigidTransform(), &source), std::bad_cast);
  EXPECT_EQ(target, *original);
}

TEST(NodeAttributes, TransformFromSurfacePlace) {
  Place2dNodeAttributes source;
  source.position << 1, 2, 3;
  source.points = {{0, 0, 3}};
  source.ellipse_centroid = source.position;
  source.boundary = {{0, 0, 3}, {2, 0, 3}, {2, 4, 3}, {0, 4, 3}};
  source.ellipse_matrix_expand = Eigen::Vector2d(1, 2).asDiagonal();
  source.ellipse_matrix_compress = Eigen::Vector2d(1, 0.25).asDiagonal();
  Place2dNodeAttributes target;
  NodeAttributes& attributes = target;
  for (size_t i = 0; i < 2; ++i) {
    attributes.transform(rigidTransform(), &source);
    EXPECT_TRUE(target.position.isApprox(Eigen::Vector3d(2, 6, 9)));
    EXPECT_TRUE(target.ellipse_centroid.isApprox(Eigen::Vector3d(2, 6, 9)));
    ASSERT_EQ(target.boundary.size(), 4u);
    EXPECT_TRUE(target.boundary.front().isApprox(Eigen::Vector3d(4, 5, 9)));
    EXPECT_TRUE(target.ellipse_matrix_compress.isApprox(
        Eigen::Vector2d(0.25, 1).asDiagonal().toDenseMatrix()));
    ASSERT_EQ(target.points.size(), 1u);
    EXPECT_TRUE(target.points.front().isApprox(Eigen::Vector3f(4, 5, 9)));
  }

  EXPECT_TRUE(source.boundary.front().isApprox(Eigen::Vector3d(0, 0, 3)));
  EXPECT_TRUE(source.ellipse_centroid.isApprox(Eigen::Vector3d(1, 2, 3)));
}

TEST(NodeAttributes, TransformSurfaceInPlace) {
  Place2dNodeAttributes attrs;
  attrs.position << 1, 2, 3;
  attrs.points = {{0, 0, 3}};
  attrs.ellipse_centroid = attrs.position;
  attrs.boundary = {{0, 0, 3}, {2, 0, 3}, {2, 4, 3}, {0, 4, 3}};
  attrs.ellipse_matrix_expand = Eigen::Matrix2d::Identity();
  attrs.ellipse_matrix_compress = Eigen::Matrix2d::Identity();
  attrs.transform(rigidTransform());
  EXPECT_TRUE(attrs.points.front().isApprox(Eigen::Vector3f(4, 5, 9)));
  EXPECT_TRUE(attrs.position.isApprox(Eigen::Vector3d(2, 6, 9)));
  EXPECT_TRUE(attrs.ellipse_centroid.isApprox(Eigen::Vector3d(2, 6, 9)));
  EXPECT_TRUE(attrs.boundary.front().isApprox(Eigen::Vector3d(4, 5, 9)));
}

TEST(NodeAttributes, TransformEllipseWithoutBoundary) {
  Place2dNodeAttributes source;
  source.position << 1, 2, 3;
  source.ellipse_centroid = source.position;
  source.ellipse_matrix_expand = Eigen::Vector2d(1, 2).asDiagonal();
  source.ellipse_matrix_compress = Eigen::Vector2d(1, 0.25).asDiagonal();
  Place2dNodeAttributes target;
  target.transform(rigidTransform(), &source);
  EXPECT_TRUE(target.boundary.empty());
  EXPECT_TRUE(target.ellipse_centroid.isApprox(Eigen::Vector3d(2, 6, 9)));
  EXPECT_TRUE(target.ellipse_matrix_compress.isApprox(
      Eigen::Vector2d(0.25, 1).asDiagonal().toDenseMatrix()));
}

}  // namespace spark_dsg
