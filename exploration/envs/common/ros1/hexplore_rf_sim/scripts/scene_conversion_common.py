"""Offline converter helpers retained from convert_garage_scene.py (7b61d25^).

The Garage-only CLI was removed upstream, but Campus/AEDE still import these.
Keep its XML representation unchanged; this does not alter the RF solver.
"""
import hashlib
from pathlib import Path

COLLADA_NS = {"c": "http://www.collada.org/2005/11/COLLADASchema"}


def sha256(path):
    digest = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def scene_xml(material_type, surface_slab_thickness_m):
    return """<scene version="2.1.0">
  <bsdf type="itu-radio-material" id="garage-structure-material">
    <string name="type" value="{material}"/>
    <float name="thickness" value="{thickness:.9g}"/>
  </bsdf>
  <shape type="ply" id="mesh-garage-structure">
    <string name="filename" value="garage.ply"/>
    <boolean name="face_normals" value="true"/>
    <ref id="garage-structure-material" name="bsdf"/>
  </shape>
</scene>
""".format(material=material_type, thickness=surface_slab_thickness_m)
