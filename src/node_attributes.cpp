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
#include "spark_dsg/node_attributes.h"

#include <numbers>

#include "spark_dsg/serialization/attribute_registry.h"
#include "spark_dsg/serialization/attribute_serialization.h"
#include "spark_dsg/serialization/binary_conversions.h"
#include "spark_dsg/serialization/json_conversions.h"
#include "spark_dsg/serialization/versioning.h"

namespace nlohmann {

template <typename Rep, typename Period>
struct adl_serializer<std::chrono::duration<Rep, Period>> {
  static void to_json(json& j, const std::chrono::duration<Rep, Period>& duration) {
    j = std::chrono::nanoseconds(duration).count();
  }

  static void from_json(const json& j, std::chrono::duration<Rep, Period>& duration) {
    const auto stamp_ns = j.get<int64_t>();
    duration = std::chrono::nanoseconds(stamp_ns);
  }
};

}  // namespace nlohmann

namespace spark_dsg {

using serialization::RegistrationInfo;
using NodeRegistry = serialization::AttributeRegistry<NodeAttributes>;

const RegistrationInfo& SemanticNodeAttributes::registrationImpl() const {
  static const auto info = NodeRegistry::registration("SemanticNodeAttributes");
  return info;
}

const RegistrationInfo& ObjectNodeAttributes::registrationImpl() const {
  static const auto info = NodeRegistry::registration("ObjectNodeAttributes");
  return info;
}

const RegistrationInfo& RoomNodeAttributes::registrationImpl() const {
  static const auto info = NodeRegistry::registration("RoomNodeAttributes");
  return info;
}

const RegistrationInfo& PlaceNodeAttributes::registrationImpl() const {
  static const auto info = NodeRegistry::registration("PlaceNodeAttributes");
  return info;
}

const RegistrationInfo& Place2dNodeAttributes::registrationImpl() const {
  static const auto info = NodeRegistry::registration("Place2dNodeAttributes");
  return info;
}

const RegistrationInfo& AgentNodeAttributes::registrationImpl() const {
  static const auto info = NodeRegistry::registration("AgentNodeAttributes");
  return info;
}

const RegistrationInfo& KhronosObjectAttributes::registrationImpl() const {
  static const auto info = NodeRegistry::registration("KhronosObjectAttributes");
  return info;
}

const RegistrationInfo& TraversabilityNodeAttributes::registrationImpl() const {
  static const auto info = NodeRegistry::registration("TraversabilityNodeAttributes");
  return info;
}

const RegistrationInfo& TravNodeAttributes::registrationImpl() const {
  static const auto info = NodeRegistry::registration("TravNodeAttributes");
  return info;
}

const RegistrationInfo& PolygonPlaceNodeAttributes::registrationImpl() const {
  static const auto info = NodeRegistry::registration("PolygonPlaceNodeAttributes");
  return info;
}

bool operator==(const NearestVertexInfo& lhs, const NearestVertexInfo& rhs) {
  const auto block_equal = Eigen::Map<const Eigen::Vector3i>(lhs.block) ==
                           Eigen::Map<const Eigen::Vector3i>(rhs.block);
  const auto pos_equal = Eigen::Map<const Eigen::Vector3d>(lhs.voxel_pos) ==
                         Eigen::Map<const Eigen::Vector3d>(rhs.voxel_pos);
  return block_equal && pos_equal && lhs.vertex == rhs.vertex && lhs.label == rhs.label;
}

SemanticNodeAttributes::SemanticNodeAttributes()
    : NodeAttributes(), name(""), semantic_label(NO_SEMANTIC_LABEL) {}

NodeAttributes::Ptr SemanticNodeAttributes::clone() const {
  return std::make_unique<SemanticNodeAttributes>(*this);
}

void SemanticNodeAttributes::transform(const Eigen::Isometry3d& transform,
                                       const NodeAttributes* source) {
  const auto& original =
      source ? dynamic_cast<const SemanticNodeAttributes&>(*source) : *this;
  NodeAttributes::transform(transform, source);
  bounding_box = original.bounding_box;
  bounding_box.transform(transform);
}

bool SemanticNodeAttributes::hasLabel() const {
  return semantic_label != NO_SEMANTIC_LABEL;
}

bool SemanticNodeAttributes::hasFeature() const {
  return semantic_feature.rows() * semantic_feature.cols() != 0;
}

std::ostream& SemanticNodeAttributes::fill_ostream(std::ostream& out) const {
  NodeAttributes::fill_ostream(out);
  out << "\n  - color: " << color << "\n"
      << "  - name: '" << name << "'\n"
      << "  - bounding box: " << bounding_box << "\n"
      << "  - label: " << std::to_string(semantic_label) << "\n"
      << "  - feature: [" << semantic_feature.rows() << " x " << semantic_feature.cols()
      << "]\n"
      << "  - concentration: [" << feature_concentration.rows() << " x "
      << feature_concentration.cols() << "]";
  return out;
}

void SemanticNodeAttributes::serialization_info() {
  NodeAttributes::serialization_info();
  serialization::field("name", name);
  serialization::field("color", color);

  serialization::field("bounding_box", bounding_box);
  serialization::field("semantic_label", semantic_label);

  const auto& version = io::GlobalInfo::loadedVersion();
  if (version <= io::Version(1, 1, 6)) {
    io::GlobalInfo::warnOutdated();

    Eigen::MatrixXf feature;
    serialization::field("semantic_feature", feature);
    if (feature.size()) {
      // this will lose information technically
      semantic_feature = feature.col(0);
    }
  } else {
    serialization::field("semantic_feature", semantic_feature);
  }

  if (version >= io::Version(1, 1, 7)) {
    serialization::field("feature_concentration", feature_concentration);
  }

  if (version >= io::Version(1, 1, 4)) {
    serialization::field("label_weights", label_weights);
  }
}

bool SemanticNodeAttributes::is_equal(const NodeAttributes& other) const {
  const auto derived = dynamic_cast<const SemanticNodeAttributes*>(&other);
  if (!derived) {
    return false;
  }

  if (!NodeAttributes::is_equal(other)) {
    return false;
  }

  return name == derived->name && color == derived->color &&
         bounding_box == derived->bounding_box &&
         semantic_label == derived->semantic_label &&
         semantic_feature == derived->semantic_feature &&
         feature_concentration == derived->feature_concentration;
}

ObjectNodeAttributes::ObjectNodeAttributes()
    : SemanticNodeAttributes(),
      mesh(true, false, false),
      registered(false),
      world_R_object(Eigen::Quaterniond::Identity()) {}

NodeAttributes::Ptr ObjectNodeAttributes::clone() const {
  return std::make_unique<ObjectNodeAttributes>(*this);
}

void ObjectNodeAttributes::transform(const Eigen::Isometry3d& transform,
                                     const NodeAttributes* source) {
  const auto& original =
      source ? dynamic_cast<const ObjectNodeAttributes&>(*source) : *this;
  SemanticNodeAttributes::transform(transform, source);
  world_R_object = transform.linear() * original.world_R_object;
  mesh = original.mesh;
}

std::ostream& ObjectNodeAttributes::fill_ostream(std::ostream& out) const {
  SemanticNodeAttributes::fill_ostream(out);
  out << "\n  - mesh: " << mesh.numVertices() << " vertices, " << mesh.numFaces()
      << " faces";
  out << "\n  - mesh_connections: " << mesh_connections.size();
  out << "\n  - registered?: " << (registered ? "yes" : "no");
  out << "\n  - world_R_object: " << "{w: " << world_R_object.w() << ", "
      << world_R_object.x() << ", " << world_R_object.y() << ", " << world_R_object.z()
      << "}";
  return out;
}

void ObjectNodeAttributes::serialization_info() {
  SemanticNodeAttributes::serialization_info();
  serialization::field("mesh_connections", mesh_connections);
  serialization::field("registered", registered);
  serialization::field("world_R_object", world_R_object);
  if (io::GlobalInfo::loadedVersion() >= io::Version(1, 2, 1)) {
    serialization::field("mesh", mesh);
  }
}

template <typename Scalar>
bool quaternionsEqual(const Eigen::Quaternion<Scalar>& lhs,
                      const Eigen::Quaternion<Scalar>& rhs) {
  return lhs.w() == rhs.w() && lhs.x() == rhs.x() && lhs.y() == rhs.y() &&
         lhs.z() == rhs.z();
}

bool ObjectNodeAttributes::is_equal(const NodeAttributes& other) const {
  const auto derived = dynamic_cast<const ObjectNodeAttributes*>(&other);
  if (!derived) {
    return false;
  }

  if (!SemanticNodeAttributes::is_equal(other)) {
    return false;
  }

  return mesh == derived->mesh && mesh_connections == derived->mesh_connections &&
         registered == derived->registered &&
         quaternionsEqual(world_R_object, derived->world_R_object);
}

RoomNodeAttributes::RoomNodeAttributes() : SemanticNodeAttributes() {}

NodeAttributes::Ptr RoomNodeAttributes::clone() const {
  return std::make_unique<RoomNodeAttributes>(*this);
}

std::ostream& RoomNodeAttributes::fill_ostream(std::ostream& out) const {
  SemanticNodeAttributes::fill_ostream(out);
  return out;
}

void RoomNodeAttributes::serialization_info() {
  SemanticNodeAttributes::serialization_info();
  serialization::field("semantic_class_probabilities", semantic_class_probabilities);
}

bool RoomNodeAttributes::is_equal(const NodeAttributes& other) const {
  const auto derived = dynamic_cast<const RoomNodeAttributes*>(&other);
  if (!derived) {
    return false;
  }

  return SemanticNodeAttributes::is_equal(other);
}

PlaceNodeAttributes::PlaceNodeAttributes() : PlaceNodeAttributes(0.0, 0) {}

PlaceNodeAttributes::PlaceNodeAttributes(double distance, unsigned int num_basis_points)
    : SemanticNodeAttributes(),
      distance(distance),
      num_basis_points(num_basis_points),
      frontier_scale(Eigen::Vector3d::Zero()),
      orientation(Eigen::Quaterniond::Identity()) {}

NodeAttributes::Ptr PlaceNodeAttributes::clone() const {
  return std::make_unique<PlaceNodeAttributes>(*this);
}

std::ostream& PlaceNodeAttributes::fill_ostream(std::ostream& out) const {
  SemanticNodeAttributes::fill_ostream(out);
  out << "\n  - distance: " << distance;
  out << "\n  - num basis points: " << num_basis_points;
  out << std::boolalpha << "\n  - real place: " << real_place;
  out << std::boolalpha << "\n  - need cleanup: " << need_cleanup;
  out << std::boolalpha << "\n  - active frontier: " << active_frontier;
  out << std::boolalpha << "\n  - anti frontier: " << active_frontier;
  out << "\n  - num frontier voxels: " << num_frontier_voxels;
  return out;
}

void PlaceNodeAttributes::serialization_info() {
  SemanticNodeAttributes::serialization_info();
  serialization::field("distance", distance);
  serialization::field("num_basis_points", num_basis_points);
  serialization::field("voxblox_mesh_connections", voxblox_mesh_connections);
  serialization::field("pcl_mesh_connections", pcl_mesh_connections);
  serialization::field("mesh_vertex_labels", mesh_vertex_labels);
  serialization::field("deformation_connections", deformation_connections);
  serialization::field("real_place", real_place);
  serialization::field("active_frontier", active_frontier);
  serialization::field("frontier_scale", frontier_scale);
  serialization::field("orientation", orientation);
  serialization::field("need_cleanup", need_cleanup);
  serialization::field("num_frontier_voxels", num_frontier_voxels);
  const auto& version = io::GlobalInfo::loadedVersion();
  if (version < io::Version(1, 1, 3)) {
    io::GlobalInfo::warnOutdated();
  } else {
    serialization::field("anti_frontier", anti_frontier);
  }
}

bool PlaceNodeAttributes::is_equal(const NodeAttributes& other) const {
  const auto derived = dynamic_cast<const PlaceNodeAttributes*>(&other);
  if (!derived) {
    return false;
  }

  if (!SemanticNodeAttributes::is_equal(other)) {
    return false;
  }

  return distance == derived->distance &&
         num_basis_points == derived->num_basis_points &&
         voxblox_mesh_connections == derived->voxblox_mesh_connections &&
         pcl_mesh_connections == derived->pcl_mesh_connections &&
         mesh_vertex_labels == derived->mesh_vertex_labels &&
         deformation_connections == derived->deformation_connections &&
         real_place == derived->real_place &&
         active_frontier == derived->active_frontier &&
         anti_frontier == derived->anti_frontier &&
         frontier_scale == derived->frontier_scale &&
         quaternionsEqual(orientation, derived->orientation) &&
         need_cleanup == derived->need_cleanup &&
         num_frontier_voxels == derived->num_frontier_voxels;
}

Place2dNodeAttributes::Place2dNodeAttributes()
    : SemanticNodeAttributes(),
      min_mesh_index(0),
      max_mesh_index(0),
      need_finish_merge(false),
      has_active_mesh_indices(false) {}

NodeAttributes::Ptr Place2dNodeAttributes::clone() const {
  return std::make_unique<Place2dNodeAttributes>(*this);
}

std::ostream& Place2dNodeAttributes::fill_ostream(std::ostream& out) const {
  SemanticNodeAttributes::fill_ostream(out);
  out << "\n  - boundary.size(): " << boundary.size();
  return out;
}

void Place2dNodeAttributes::serialization_info() {
  SemanticNodeAttributes::serialization_info();
  const auto& version = io::GlobalInfo::loadedVersion();
  if (version < io::Version(1, 1, 4)) {
    io::GlobalInfo::warnOutdated();
    serialization::field("boundary", boundary);
    serialization::field("ellipse_centroid", ellipse_centroid);
    serialization::field("ellipse_matrix_compress", ellipse_matrix_compress);
    serialization::field("ellipse_matrix_expand", ellipse_matrix_expand);
    serialization::field("pcl_boundary_connections", boundary_connections);
    {  // temp
      std::vector<NearestVertexInfo> temp;
      serialization::field("voxblox_mesh_connections", temp);
    }
    serialization::field("pcl_mesh_connections", mesh_connections);
    {  // temp scope
      std::vector<uint8_t> temp;
      serialization::field("mesh_vertex_labels", temp);
    }
    {  // temp scope
      std::vector<size_t> temp;
      serialization::field("deformation_connections", temp);
    }
    {  // temp scope
      bool temp;
      serialization::field("need_cleanup_splitting", temp);
    }
    serialization::field("has_active_mesh_indices", has_active_mesh_indices);
  } else {
    serialization::field("mesh_connections", mesh_connections);
    serialization::field("boundary_connections", boundary_connections);
    serialization::field("boundary", boundary);
    serialization::field("ellipse_centroid", ellipse_centroid);
    serialization::field("ellipse_matrix_compress", ellipse_matrix_compress);
    serialization::field("ellipse_matrix_expand", ellipse_matrix_expand);
    serialization::field("min_mesh_index", min_mesh_index);
    serialization::field("max_mesh_index", max_mesh_index);
    serialization::field("need_finish_merge", need_finish_merge);
    serialization::field("has_active_mesh_indices", has_active_mesh_indices);
  }
}

bool Place2dNodeAttributes::is_equal(const NodeAttributes& other) const {
  const auto derived = dynamic_cast<const Place2dNodeAttributes*>(&other);
  if (!derived) {
    return false;
  }

  if (!SemanticNodeAttributes::is_equal(other)) {
    return false;
  }

  return mesh_connections == derived->mesh_connections &&
         boundary_connections == derived->boundary_connections &&
         boundary == derived->boundary &&
         ellipse_centroid == derived->ellipse_centroid &&
         ellipse_matrix_compress == derived->ellipse_matrix_compress &&
         ellipse_matrix_expand == derived->ellipse_matrix_expand &&
         min_mesh_index == derived->min_mesh_index &&
         max_mesh_index == derived->max_mesh_index &&
         need_finish_merge == derived->need_finish_merge &&
         has_active_mesh_indices == derived->has_active_mesh_indices;
}

AgentNodeAttributes::AgentNodeAttributes() : NodeAttributes(), timestamp(0) {}

AgentNodeAttributes::AgentNodeAttributes(std::chrono::nanoseconds timestamp,
                                         const Eigen::Quaterniond& world_R_body,
                                         const Eigen::Vector3d& world_P_body,
                                         NodeId external_key)
    : NodeAttributes(world_P_body),
      timestamp(timestamp),
      world_R_body(world_R_body),
      external_key(external_key) {}

NodeAttributes::Ptr AgentNodeAttributes::clone() const {
  return std::make_unique<AgentNodeAttributes>(*this);
}

void AgentNodeAttributes::transform(const Eigen::Isometry3d& transform,
                                    const NodeAttributes* source) {
  const auto& original =
      source ? dynamic_cast<const AgentNodeAttributes&>(*source) : *this;
  NodeAttributes::transform(transform, source);
  world_R_body = transform.linear() * original.world_R_body;
}

std::ostream& AgentNodeAttributes::fill_ostream(std::ostream& out) const {
  NodeAttributes::fill_ostream(out);
  out << "\n  - orientation: " << "{w: " << world_R_body.w() << ", " << world_R_body.x()
      << ", " << world_R_body.y() << ", " << world_R_body.z() << "}";
  out << "\n  - observed_semantic_labels.size(): " << observed_semantic_labels.size();
  return out;
}

void AgentNodeAttributes::serialization_info() {
  NodeAttributes::serialization_info();
  serialization::field("timestamp", timestamp);
  serialization::field("world_R_body", world_R_body);
  serialization::field("external_key", external_key);
  serialization::field("dbow_ids", dbow_ids);
  serialization::field("dbow_values", dbow_values);
  serialization::field("observed_semantic_labels", observed_semantic_labels);
}

bool AgentNodeAttributes::is_equal(const NodeAttributes& other) const {
  const auto derived = dynamic_cast<const AgentNodeAttributes*>(&other);
  if (!derived) {
    return false;
  }

  if (!NodeAttributes::is_equal(other)) {
    return false;
  }

  return timestamp == derived->timestamp &&
         quaternionsEqual(world_R_body, derived->world_R_body) &&
         external_key == derived->external_key && dbow_ids == derived->dbow_ids &&
         dbow_values == derived->dbow_values &&
         observed_semantic_labels == derived->observed_semantic_labels;
}

NodeAttributes::Ptr KhronosObjectAttributes::clone() const {
  return std::make_unique<KhronosObjectAttributes>(*this);
}

std::ostream& KhronosObjectAttributes::fill_ostream(std::ostream& out) const {
  ObjectNodeAttributes::fill_ostream(out);
  out << "\n  - first_observed_ns: ";
  for (uint64_t t : first_observed_ns) {
    out << t << " ";
  }

  out << "\n  - last_observed_ns: ";
  for (uint64_t t : last_observed_ns) {
    out << t << " ";
  }

  return out;
}

void KhronosObjectAttributes::serialization_info() {
  ObjectNodeAttributes::serialization_info();
  serialization::field("first_observed_ns", first_observed_ns);
  serialization::field("last_observed_ns", last_observed_ns);
  serialization::field("trajectory_positions", trajectory_positions);
  serialization::field("trajectory_timestamps", trajectory_timestamps);
  serialization::field("dynamic_object_points", dynamic_object_points);
  serialization::field("details", details);
  if (io::GlobalInfo::loadedVersion() < io::Version(1, 2, 1)) {
    serialization::field("mesh", mesh);
  }
}

bool KhronosObjectAttributes::is_equal(const NodeAttributes& other) const {
  const auto derived = dynamic_cast<const KhronosObjectAttributes*>(&other);
  if (!derived) {
    return false;
  }

  if (!ObjectNodeAttributes::is_equal(other)) {
    return false;
  }

  return first_observed_ns == derived->first_observed_ns &&
         last_observed_ns == derived->last_observed_ns &&
         trajectory_positions == derived->trajectory_positions &&
         dynamic_object_points == derived->dynamic_object_points &&
         details == derived->details;
}

bool BoundaryInfo::operator==(const BoundaryInfo& other) const {
  return min == other.min && max == other.max && states == other.states;
}

NodeAttributes::Ptr TraversabilityNodeAttributes::clone() const {
  return std::make_unique<TraversabilityNodeAttributes>(*this);
}

std::ostream& TraversabilityNodeAttributes::fill_ostream(std::ostream& out) const {
  SemanticNodeAttributes::fill_ostream(out);
  out << "  - min: " << boundary.min.transpose() << "\n"
      << "  - max: " << boundary.max.transpose() << "\n"
      << "  - first_observed_ns: " << first_observed_ns << "\n"
      << "  - last_observed_ns: " << last_observed_ns << "\n"
      << "  - distance: " << distance << "\n";
  return out;
}

void TraversabilityNodeAttributes::serialization_info() {
  SemanticNodeAttributes::serialization_info();
  serialization::field("first_observed_ns", first_observed_ns);
  serialization::field("last_observed_ns", last_observed_ns);
  serialization::field("distance", distance);
  serialization::field("min", boundary.min);
  serialization::field("max", boundary.max);

  // Workaround for state serialization.
  for (size_t i = 0; i < 4; ++i) {
    std::vector<uint8_t> s;
    s.reserve(boundary.states[i].size());
    for (const auto& state : boundary.states[i]) {
      s.push_back(static_cast<uint8_t>(state));
    }
    serialization::field("states_" + std::to_string(i), s);
    boundary.states[i].clear();
    boundary.states[i].reserve(s.size());
    for (const auto& state : s) {
      boundary.states[i].push_back(static_cast<TraversabilityState>(state));
    }
  }

  const auto& version = io::GlobalInfo::loadedVersion();
  if (version < io::Version(1, 1, 4)) {
    io::GlobalInfo::warnOutdated();
    if (version == io::Version(1, 1, 3)) {
      // Backwards compatibility for cognition labels.
      std::map<int, float> temp;
      serialization::field("cognition_labels", temp);
      label_weights.clear();
      for (const auto& [label, weight] : temp) {
        label_weights[static_cast<Label>(label)] = weight;
      }
    }
  }
}

bool TraversabilityNodeAttributes::is_equal(const NodeAttributes& other) const {
  const auto derived = dynamic_cast<const TraversabilityNodeAttributes*>(&other);
  if (!derived) {
    return false;
  }

  if (!NodeAttributes::is_equal(other)) {
    return false;
  }

  return boundary == derived->boundary && distance == derived->distance &&
         first_observed_ns == derived->first_observed_ns &&
         last_observed_ns == derived->last_observed_ns;
}

NodeAttributes::Ptr TravNodeAttributes::clone() const {
  return std::make_unique<TravNodeAttributes>(*this);
}

std::ostream& TravNodeAttributes::fill_ostream(std::ostream& out) const {
  SemanticNodeAttributes::fill_ostream(out);
  out << "  - first_observed_ns: " << first_observed_ns << "\n"
      << "  - last_observed_ns: " << last_observed_ns << "\n"
      << "  - num states: " << states.size() << "\n"
      << "  - num radii: " << radii.size() << "\n"
      << "  - min radius: " << min_radius << "\n"
      << "  - max radius: " << max_radius;
  return out;
}

void TravNodeAttributes::serialization_info() {
  const auto& version = io::GlobalInfo::loadedVersion();
  if (version <= io::Version(1, 1, 5)) {
    io::GlobalInfo::warnOutdated();
    NodeAttributes::serialization_info();
  } else {
    SemanticNodeAttributes::serialization_info();
  }

  serialization::field("first_observed_ns", first_observed_ns);
  serialization::field("last_observed_ns", last_observed_ns);
  serialization::field("radii", radii);
  serialization::field("min_radius", min_radius);
  serialization::field("max_radius", max_radius);

  // Workaround for state serialization.
  std::vector<uint8_t> s;
  s.reserve(states.size());
  for (const auto& state : states) {
    s.push_back(static_cast<uint8_t>(state));
  }
  serialization::field("states", s);
  states.clear();
  states.reserve(s.size());
  for (const auto& state : s) {
    states.push_back(static_cast<TraversabilityState>(state));
  }
}

bool TravNodeAttributes::is_equal(const NodeAttributes& other) const {
  const auto derived = dynamic_cast<const TravNodeAttributes*>(&other);
  if (!derived) {
    return false;
  }

  if (!SemanticNodeAttributes::is_equal(other)) {
    return false;
  }

  return states == derived->states && radii == derived->radii &&
         min_radius == derived->min_radius && max_radius == derived->max_radius &&
         first_observed_ns == derived->first_observed_ns &&
         last_observed_ns == derived->last_observed_ns;
}

void TravNodeAttributes::fromExteriorPoints(
    const std::vector<Eigen::Vector3d>& points_W,
    const TraversabilityStates& states_in) {
  radii = std::vector<double>(radii.size(), std::numeric_limits<double>::max());
  states = TraversabilityStates(radii.size(), TraversabilityState::INTRAVERSABLE);
  min_radius = std::numeric_limits<double>::max();
  max_radius = 0.0;

  // Update all bins with points.
  for (size_t i = 0; i < points_W.size(); ++i) {
    const Eigen::Vector3d point_L = points_W[i] - position;
    const double distance = point_L.norm();
    min_radius = std::min(min_radius, distance);
    max_radius = std::max(max_radius, distance);
    const size_t bin = getBin(point_L);

    radii[bin] = std::min(radii[bin], distance);
    if (i < states_in.size()) {
      // Need separate implementation of fusion for agglomeration of states.
      if (states_in[i] == TraversabilityState::TRAVERSABLE) {
        states[bin] = TraversabilityState::TRAVERSABLE;
      } else if (states_in[i] == TraversabilityState::UNKNOWN &&
                 states[bin] != TraversabilityState::UNKNOWN) {
        states[bin] = TraversabilityState::UNKNOWN;
      }
    }
  }

  // Fill in empty bins.
  for (size_t i = 0; i < radii.size(); ++i) {
    if (radii[i] == std::numeric_limits<double>::max()) {
      radii[i] = min_radius;
      states[i] = TraversabilityState::UNKNOWN;
    }
  }
}

void TravNodeAttributes::clear() {
  radii.clear();
  states.clear();
  min_radius = 0.0;
  max_radius = 0.0;
}

double TravNodeAttributes::getBinPercentage(const Eigen::Vector3d& point_L) const {
  const double angle = std::atan2(point_L.y(), point_L.x()) / (2.0 * std::numbers::pi);
  return angle >= 0.0 ? angle : angle + 1.0;
}

size_t TravNodeAttributes::getBin(const Eigen::Vector3d& point_L) const {
  return static_cast<size_t>(getBinPercentage(point_L) * radii.size());
}

bool TravNodeAttributes::contains(const Eigen::Vector3d& point_W) const {
  const Eigen::Vector3d p_L = point_W - position;  // local frame
  const double distance = p_L.norm();
  if (distance < min_radius) {
    return true;
  }
  if (distance > max_radius) {
    return false;
  }

  // Check detailed by interpolating the bin.
  const double bin = getBinPercentage(p_L);
  size_t bin_left = static_cast<size_t>(std::floor(bin * radii.size()));
  size_t bin_right = (bin_left + 1) % radii.size();
  double distance_max =
      radii[bin_left] + (radii[bin_right] - radii[bin_left]) *
                            (bin * radii.size() - static_cast<double>(bin_left));
  return distance <= distance_max;
}

Eigen::Vector3d TravNodeAttributes::getBoundaryPoint(size_t bin,
                                                     bool in_world_frame) const {
  const double angle = (static_cast<double>(bin) / static_cast<double>(radii.size())) *
                       2.0 * std::numbers::pi;
  const Eigen::Vector3d point_L(
      radii[bin] * std::cos(angle), radii[bin] * std::sin(angle), 0.0);
  if (in_world_frame) {
    return position + point_L;
  } else {
    return point_L;
  }
}

bool TravNodeAttributes::intersects(const TravNodeAttributes& other) const {
  const double distance = (other.position - position).norm();
  if (distance > (max_radius + other.max_radius)) {
    return false;
  }
  if (distance < (min_radius + other.min_radius)) {
    return true;
  }

  // Check detailed intersection.
  // TODO(lschmid): For now a simple approximation by checking the corner points only.
  for (size_t i = 0; i < other.radii.size(); ++i) {
    if (contains(other.getBoundaryPoint(i, true))) {
      return true;
    }
  }
  return false;
}

double TravNodeAttributes::area() const {
  double area = 0.0;
  const size_t N = radii.size();
  const double angle_increment =
      std::sin((2.0 * std::numbers::pi) / static_cast<double>(N));
  for (size_t i = 0; i < N; ++i) {
    const double r1 = radii[i];
    const double r2 = radii[(i + 1) % N];
    area += 0.5 * r1 * r2 * angle_increment;
  }
  return area;
}

PolygonPlaceNodeAttributes::PolygonPlaceNodeAttributes()
    : SemanticNodeAttributes(), max_z(std::numeric_limits<double>::infinity()) {}

NodeAttributes::Ptr PolygonPlaceNodeAttributes::clone() const {
  return std::make_unique<PolygonPlaceNodeAttributes>(*this);
}

void PolygonPlaceNodeAttributes::transform(const Eigen::Isometry3d& transform,
                                           const NodeAttributes* source) {
  // boundary transformation happens before the position transformation to get true z
  const auto pz = source ? source->position.z() : position.z();
  const auto& original =
      source ? dynamic_cast<const PolygonPlaceNodeAttributes&>(*source) : *this;
  for (size_t i = 0; i < original.boundary.size(); ++i) {
    const auto point = original.boundary[i];
    const Eigen::Vector3d to_transform(point.x(), point.y(), pz);
    const Eigen::Vector3d transformed = transform * to_transform;
    boundary[i] = transformed.cast<float>().head<2>();
  }

  SemanticNodeAttributes::transform(transform, source);
}

std::ostream& PolygonPlaceNodeAttributes::fill_ostream(std::ostream& out) const {
  SemanticNodeAttributes::fill_ostream(out);
  out << "\n  - max_z: " << max_z;
  out << "\n  - boundary: " << boundary.size() << " elements";
  return out;
}

void PolygonPlaceNodeAttributes::serialization_info() {
  SemanticNodeAttributes::serialization_info();
  serialization::field("boundary", boundary);
  serialization::field("min_z", max_z);
}

bool PolygonPlaceNodeAttributes::is_equal(const NodeAttributes& other) const {
  const auto derived = dynamic_cast<const PolygonPlaceNodeAttributes*>(&other);
  if (!derived) {
    return false;
  }

  if (!SemanticNodeAttributes::is_equal(other)) {
    return false;
  }

  return boundary == derived->boundary && max_z == derived->max_z;
}

}  // namespace spark_dsg
