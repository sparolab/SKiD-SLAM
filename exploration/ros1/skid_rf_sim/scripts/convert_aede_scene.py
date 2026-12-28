#!/usr/bin/env python3
"""Convert an AEDE environment mesh (tunnel, indoor, ...) into a Sionna RT scene in Gazebo world coordinates.

Same Collada traversal, PLY/XML writer and metadata contract as convert_campus_scene.py, but the
world-from-mesh transform comes from the AEDE model.sdf <pose> (the worlds include the model without
an override). No geometry simplification. Material is uncalibrated concrete like Campus.
"""
import argparse, json
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from scene_conversion_common import sha256, scene_xml
from convert_campus_scene import parse_campus, write_ply, pose_matrix


def model_transform(model_sdf, scenario):
    root = ET.parse(str(model_sdf)).getroot(); model = root.find("model")
    link = model.find("link")
    uris = [p.findtext("geometry/mesh/uri") for p in link.findall("collision") + link.findall("visual")]
    if len(set(uris)) != 1 or not uris[0].endswith(f"{scenario}.dae"):
        raise ValueError("Expected one shared collision/visual mesh " + str(uris))
    return pose_matrix(model.findtext("pose")) @ pose_matrix(link.findtext("pose"))


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--scenario", required=True); ap.add_argument("--source-dae", type=Path, required=True)
    ap.add_argument("--model-sdf", type=Path, required=True); ap.add_argument("--output-dir", type=Path, required=True)
    a = ap.parse_args(); src, sdf, out = a.source_dae.resolve(), a.model_sdf.resolve(), a.output_dir.resolve()
    T = model_transform(sdf, a.scenario)
    points, faces, instances, ignored = parse_campus(src, T)
    out.mkdir(parents=True, exist_ok=False)
    ply, xml = out / f"{a.scenario}.ply", out / f"{a.scenario}.xml"
    write_ply(ply, points, faces)
    with xml.open("x") as s: s.write(scene_xml("concrete", .1).replace("garage", a.scenario))
    md = dict(schema_version=3, scenario=a.scenario, scene_id=f"{a.scenario}_aede_bf0cba7_full_geometry_v1",
        source_dae=str(src), source_dae_sha256=sha256(src), source_world=str(sdf), source_world_sha256=sha256(sdf),
        converter=str(Path(__file__).resolve()), converter_sha256=sha256(__file__), collada_unit_meter=1., collada_up_axis="Z_UP",
        world_from_dae=T.tolist(), sionna_from_gazebo_world="identity; metres; right-handed Z-up",
        geometry_instance_count=len(instances), vertex_count=len(points), triangle_count=len(faces),
        ignored_zero_area_line_primitives=ignored, bounds_min_m=points.min(0).astype(float).tolist(),
        bounds_max_m=points.max(0).astype(float).tolist(), geometry_instances=instances,
        generated_ply=str(ply), generated_ply_sha256=sha256(ply), generated_xml=str(xml), generated_xml_sha256=sha256(xml),
        geometry_clipped=False, geometry_decimated=False,
        radio_material=dict(type="concrete", model="Sionna ITU-R P.2040 concrete", surface_slab_thickness_m=.1,
                            calibrated_measurement=False, material_classification_from_textures=False),
        simplifications=["All surfaces use uncalibrated concrete, nominal 0.1 m thickness.",
                         "No dynamic robot/body occlusion. Non-surface Collada lines do not enter the RF mesh."])
    with (out / "scene_metadata.json").open("x") as s: json.dump(md, s, indent=2, allow_nan=False); s.write("\n")
    print(json.dumps({k: md[k] for k in ["scene_id", "vertex_count", "triangle_count", "bounds_min_m", "bounds_max_m"]}))


if __name__ == "__main__":
    main()
