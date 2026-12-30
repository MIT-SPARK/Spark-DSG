"""Regression tests for upgrading mesh-connected geometry."""

import runpy
from pathlib import Path

import numpy as np
import spark_dsg as dsg

_upgrade_graph = runpy.run_path(
    Path(__file__).resolve().parents[2] / "scripts" / "upgrade_geometry.py"
)["_upgrade_graph"]


def test_upgrade_preserves_object_geometry():
    """Fill missing object geometry while preserving existing vertices and faces."""
    graph = dsg.SceneGraph()
    graph.mesh = dsg.Mesh(False, False, False, False)
    graph.mesh.resize_vertices(1)
    graph.mesh.set_pos(0, np.array([3, 0, 0], dtype=np.float32))
    existing = dsg.ObjectNodeAttributes()
    existing.mesh_connections = [0]
    vertices = [[9, 0, 0], [9, 1, 0], [9, 0, 1]]
    existing.mesh().resize_vertices(3)
    for index, point in enumerate(vertices):
        existing.mesh().set_pos(index, np.array(point, dtype=np.float32))

    existing.mesh().resize_faces(1)
    existing.mesh().set_face(0, [0, 1, 2])
    assert graph.add_node(dsg.DsgLayers.OBJECTS, 0, existing)
    legacy = dsg.ObjectNodeAttributes()
    legacy.bounding_box = dsg.BoundingBox(np.ones(3), np.array([2, 0, 0]))
    legacy.mesh_connections = [0]
    assert graph.add_node(dsg.DsgLayers.OBJECTS, 1, legacy)

    assert _upgrade_graph(graph) == (0, 1)
    preserved = graph.get_node(0).attributes.mesh()
    np.testing.assert_allclose([preserved.pos(i) for i in range(3)], vertices)
    assert preserved.face(0) == [0, 1, 2]
    np.testing.assert_allclose(graph.get_node(1).attributes.mesh().pos(0), [1, 0, 0])
    assert _upgrade_graph(graph) == (0, 0)


def test_upgrade_preserves_surface_geometry():
    """Fill missing surface points while preserving stored observations."""
    graph = dsg.SceneGraph()
    layer = dsg.DsgLayers.name_to_layer_id(dsg.DsgLayers.MESH_PLACES)
    graph.add_layer(layer.layer, layer.partition, dsg.DsgLayers.MESH_PLACES)
    graph.mesh = dsg.Mesh(False, False, False, False)
    graph.mesh.resize_vertices(1)
    graph.mesh.set_pos(0, np.array([1, 2, 3], dtype=np.float32))
    existing = dsg.Place2dNodeAttributes()
    existing.mesh_connections = [0]
    existing.points = [np.array([7, 8, 9], dtype=np.float32)]
    assert graph.add_node(dsg.DsgLayers.MESH_PLACES, 0, existing)
    legacy = dsg.Place2dNodeAttributes()
    legacy.mesh_connections = [0]
    assert graph.add_node(dsg.DsgLayers.MESH_PLACES, 1, legacy)

    assert _upgrade_graph(graph) == (1, 0)
    np.testing.assert_allclose(graph.get_node(0).attributes.points, [[7, 8, 9]])
    np.testing.assert_allclose(graph.get_node(1).attributes.points, [[1, 2, 3]])
