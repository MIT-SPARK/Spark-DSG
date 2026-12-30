#!/usr/bin/env python3
"""Explicitly upgrade mesh-connected geometry using Spark DSG 1.2.2."""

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


def _upgrade_graph(graph):
    if graph.mesh is None:
        raise ValueError("The scene graph must contain its background mesh")

    surfaces = 0
    objects = 0
    for node in graph.nodes:
        attrs = node.attributes
        if not isinstance(attrs, (dsg.Place2dNodeAttributes, dsg.ObjectNodeAttributes)):
            continue

        if not attrs.mesh_connections:
            continue

        if isinstance(attrs, dsg.Place2dNodeAttributes):
            if attrs.points:
                continue

            attrs.points = [graph.mesh.pos(index) for index in attrs.mesh_connections]
            surfaces += 1
        elif attrs.mesh().empty():
            attrs.set_mesh(
                _object_geometry(graph.mesh, attrs.mesh_connections, attrs.bounding_box)
            )
            objects += 1

    return surfaces, objects


@click.command()
@click.argument(
    "input_path", type=click.Path(exists=True, dir_okay=False, path_type=Path)
)
@click.argument("output_path", type=click.Path(dir_okay=False, path_type=Path))
def main(input_path: Path, output_path: Path) -> None:
    """Rebuild connected object and surface geometry from INPUT_PATH into OUTPUT_PATH."""
    try:
        if dsg.version() != "1.2.2":
            raise ValueError("This upgrade script requires Spark DSG 1.2.2")

        graph = dsg.SceneGraph.load(input_path)
        surfaces, objects = _upgrade_graph(graph)
        graph.save(output_path, include_mesh=True)
    except (IndexError, OSError, RuntimeError, ValueError) as error:
        raise click.ClickException(str(error)) from error

    click.echo(
        f"Updated {surfaces} surface places and {objects} objects: {output_path}"
    )


if __name__ == "__main__":
    main()
