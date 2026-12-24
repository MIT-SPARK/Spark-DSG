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
#include "spark_dsg/serialization/file_io.h"

#include <fstream>
#include <nlohmann/json.hpp>

#include "spark_dsg/node_attributes.h"
#include "spark_dsg/scene_graph.h"
#include "spark_dsg/serialization/graph_binary_serialization.h"
#include "spark_dsg/serialization/graph_json_serialization.h"
#include "spark_dsg/serialization/versioning.h"

namespace spark_dsg::io {
namespace {

// Define file extensions and types.
inline const std::string JSON_EXTENSION = ".json";
inline const std::string BSON_EXTENSION = ".bson";
inline const std::string BINARY_EXTENSION = ".sparkdsg";

Mesh objectGeometry(const Mesh& mesh, const ObjectNodeAttributes& object) {
  Mesh geometry(mesh.has_colors,
                mesh.has_timestamps,
                mesh.has_labels,
                mesh.has_first_seen_stamps);
  geometry.resizeVertices(object.mesh_connections.size());
  size_t target = 0;
  for (const auto index : object.mesh_connections) {
    geometry.setPos(target, object.bounding_box.pointToBoxFrame(mesh.pos(index)));
    if (mesh.has_colors) {
      geometry.setColor(target, mesh.color(index));
    }

    if (mesh.has_timestamps) {
      geometry.setTimestamp(target, mesh.timestamp(index));
    }

    if (mesh.has_labels) {
      geometry.setLabel(target, mesh.label(index));
    }

    if (mesh.has_first_seen_stamps) {
      geometry.setFirstSeenTimestamp(target, mesh.firstSeenTimestamp(index));
    }

    ++target;
  }

  return geometry;
}

void populateGeometry(SceneGraph& graph) {
  const auto mesh = graph.mesh();
  if (!mesh) {
    return;
  }

  for (const auto& layer : graph.all_layers()) {
    for (const auto& node : layer.nodes()) {
      auto surface = node.tryAttributes<Place2dNodeAttributes>();
      if (surface && surface->points.empty() && !surface->mesh_connections.empty()) {
        std::vector<Eigen::Vector3f> points;
        points.reserve(surface->mesh_connections.size());
        for (const auto index : surface->mesh_connections) {
          points.push_back(mesh->pos(index));
        }

        surface->points = std::move(points);
        if (!surface->num_support_points) {
          surface->num_support_points = surface->points.size();
        }
      }

      auto object = node.tryAttributes<ObjectNodeAttributes>();
      if (!object || object->mesh.numVertices() || object->mesh_connections.empty()) {
        continue;
      }

      object->mesh = objectGeometry(*mesh, *object);
    }
  }
}

}  // namespace

FileType identifyFileType(const std::filesystem::path& filepath) {
  const auto ext = std::filesystem::path(filepath).extension().string();
  if (ext.empty()) {
    return FileType::NONE;
  } else if (ext == JSON_EXTENSION || ext == BSON_EXTENSION) {
    return FileType::JSON;
  } else if (ext == BINARY_EXTENSION) {
    return FileType::BINARY;
  }

  return FileType::UNKNOWN;
}

FileType verifyFileExtension(std::filesystem::path& filepath) {
  io::FileType type = io::identifyFileType(filepath);
  if (type == io::FileType::NONE) {
    // If no file extension is provided, default to binary.
    type = io::FileType::BINARY;
    filepath += io::BINARY_EXTENSION;
    return type;
  }

  // Check the file extension is valid.
  if (type == io::FileType::UNKNOWN) {
    throw std::string("Invalid file extension for '" + filepath.string() +
                      "'. Supported are '" + io::BINARY_EXTENSION + "', '" +
                      io::JSON_EXTENSION + "', '" + io::BSON_EXTENSION +
                      "', and no extension (defaults to binary save mode).");
  }

  return type;
}

void saveDsgBinary(const SceneGraph& graph,
                   const std::filesystem::path& filepath,
                   bool include_mesh) {
  const auto header = FileHeader::current();
  const auto header_buffer = header.serializeToBinary();

  std::vector<uint8_t> graph_buffer;
  writeGraph(graph, graph_buffer, include_mesh);

  std::ofstream out(filepath, std::ios::out | std::ios::binary);
  out.write(reinterpret_cast<const char*>(header_buffer.data()), header_buffer.size());
  out.write(reinterpret_cast<const char*>(graph_buffer.data()), graph_buffer.size());
}

std::unique_ptr<SceneGraph> loadDsgBinary(const std::filesystem::path& filepath) {
  std::ifstream infile(filepath, std::ios::in | std::ios::binary);
  std::vector<uint8_t> buffer((std::istreambuf_iterator<char>(infile)),
                              std::istreambuf_iterator<char>());

  size_t offset;
  const auto header = FileHeader::deserializeFromBinary(buffer, &offset);
  if (!header) {
    throw std::domain_error("Unable to deserialize '" + filepath.string() +
                            "': unable to find version");
  }

  if (header->version < Version::min_supported()) {
    throw std::domain_error(
        "File version is too old to load: " + header->version.toString() + " < " +
        Version::min_supported().toString());
  }

  GlobalInfo::ScopedInfo info(*header);
  auto graph = readGraph(buffer.data() + offset, buffer.size() - offset);
  if (graph) {
    populateGeometry(*graph);
  }

  return graph;
}

void saveDsgJson(const SceneGraph& graph,
                 const std::filesystem::path& filepath,
                 bool include_mesh) {
  nlohmann::json record;
  writeGraph(graph, record, include_mesh);
  std::ofstream outfile(filepath);
  outfile << record;
}

std::unique_ptr<SceneGraph> loadDsgJson(const std::filesystem::path& filepath) {
  std::ifstream infile(filepath);
  const auto record = nlohmann::json::parse(infile);
  auto graph = readGraph(record);
  if (graph) {
    populateGeometry(*graph);
  }

  return graph;
}

void saveDsgToFile(const SceneGraph& graph,
                   std::filesystem::path filepath,
                   bool include_mesh) {
  const auto type = io::verifyFileExtension(filepath);
  if (type == io::FileType::JSON) {
    io::saveDsgJson(graph, filepath, include_mesh);
    return;
  }

  // Can only be binary after verification.
  io::saveDsgBinary(graph, filepath, include_mesh);
}

std::unique_ptr<SceneGraph> loadDsgFromFile(const std::filesystem::path& filepath) {
  if (!std::filesystem::exists(filepath)) {
    throw std::runtime_error("graph file does not exist: " + filepath.string());
  }

  auto path_for_verification = filepath;
  const auto type = verifyFileExtension(path_for_verification);
  if (type == FileType::JSON) {
    return loadDsgJson(filepath);
  }

  return loadDsgBinary(filepath);
}

}  // namespace spark_dsg::io
