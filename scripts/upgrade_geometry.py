#!/usr/bin/env python3
"""Convert mesh connections to explicit node geometry."""

from pathlib import Path

import click
import spark_dsg as dsg


def _object_geometry(mesh, indices, bounding_box):
    geometry = dsg.Mesh(
        mesh.has_colors,
        mesh.has_timestamps,
        mesh.has_labels,
        mesh.has_first_seen_stamps,
    )
    geometry.resize_vertices(len(indices))
    for target, index in enumerate(indices):
        point = mesh.pos(index) - bounding_box.world_P_center
        if bounding_box.has_rotation():
            point = bounding_box.world_R_center.T @ point

        geometry.set_pos(target, point)
        if mesh.has_colors:
            geometry.set_color(target, mesh.color(index))

        if mesh.has_timestamps:
            geometry.set_timestamp(target, mesh.timestamp(index))

        if mesh.has_labels:
            geometry.set_label(target, mesh.label(index))

        if mesh.has_first_seen_stamps:
            geometry.set_first_seen_timestamp(target, mesh.first_seen_timestamp(index))

    return geometry


def _upgrade_objects(graph: dsg.SceneGraph):
    count = 0
    mesh = graph.mesh
    for node in graph.nodes:
        attrs = node.attributes
        if not isinstance(attrs, dsg.ObjectNodeAttributes):
            continue

        if not attrs.mesh_connections:
            continue

        if not attrs.mesh().empty():
            continue

        geom = _object_geometry(mesh, attrs.mesh_connections, attrs.bounding_box)
        attrs.set_mesh(geom)
        count += 1

    return count


def _upgrade_places(graph):
    count = 0
    mesh = graph.mesh
    for node in graph.nodes:
        attrs = node.attributes
        if not isinstance(attrs, dsg.Place2dNodeAttributes):
            continue

        if not attrs.mesh_connections:
            continue

        if attrs.points:
            continue

        attrs.points = [mesh.pos(index) for index in attrs.mesh_connections]
        count += 1

    return count


def _upgrade_graph(graph):
    if graph.mesh is None:
        raise ValueError("The scene graph must contain its background mesh")

    surfaces = _upgrade_places(graph)
    objects = _upgrade_objects(graph)
    return surfaces, objects


@click.command()
@click.argument("graph", type=click.Path(exists=True, dir_okay=False, path_type=Path))
@click.argument("output", type=click.Path(dir_okay=False, path_type=Path))
def main(graph: Path, output: Path) -> None:
    """Rebuild connected object and surface geometry from GRAPH into OUTPUT_PATH."""
    if dsg.version() != "1.2.2":
        raise ValueError("This upgrade script requires Spark DSG 1.2.2")

    G = dsg.SceneGraph.load(graph)
    surfaces, objects = _upgrade_graph(G)
    G.save(output, include_mesh=True)
    click.echo(f"Updated {surfaces} places and {objects} objects: {output}")


if __name__ == "__main__":
    main()
