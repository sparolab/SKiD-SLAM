import copy
import importlib.util
import json
from pathlib import Path
import sys
import tempfile
import unittest

import numpy as np

PACKAGE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE / 'scripts'))
sys.path.insert(0, str(PACKAGE / 'python'))
from convert_campus_scene import parse_campus, pose_matrix, world_mesh_transform, write_ply
from hexplore_rf_sim.scene_contract import validate_campus_scene, validate_scene_scenario, sha256
from hexplore_rf_sim.ipc_contract import ContractError


DAE = '''<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema">
<asset><unit meter="1"/><up_axis>Z_UP</up_axis></asset>
<library_geometries><geometry id="g"><mesh>
<source id="p"><float_array>0 0 0 1 0 0 0 1 0</float_array><technique_common><accessor count="3" stride="3"/></technique_common></source>
<vertices id="v"><input semantic="POSITION" source="#p"/></vertices>
<triangles count="1" material="visual_only"><input semantic="VERTEX" source="#v" offset="0"/><p>0 1 2</p></triangles>
</mesh></geometry></library_geometries>
<library_visual_scenes><visual_scene id="s"><node id="parent"><matrix>2 0 0 10 0 2 0 20 0 0 2 30 0 0 0 1</matrix>
<node id="child"><matrix>1 0 0 1 0 1 0 0 0 0 1 0 0 0 0 1</matrix><instance_geometry url="#g"/></node>
</node></visual_scene></library_visual_scenes><scene><instance_visual_scene url="#s"/></scene></COLLADA>'''
WORLD = '''<sdf><world><model name="map"><pose>0 0 1 0 0 0</pose><link>
<collision><geometry><mesh><uri>model://campus/meshes/campus.dae</uri></mesh></geometry></collision>
<visual><geometry><mesh><uri>model://campus/meshes/campus.dae</uri></mesh></geometry></visual>
</link></model></world></sdf>'''


class CampusSceneTests(unittest.TestCase):
    def test_legacy_garage_allowed_but_campus_cannot_be_mislabeled(self):
        validate_scene_scenario('garage',dict(scene_id='garage_aede_bf0cba7_paired_boundary_v2'))
        for scenario, metadata in [('garage',dict(scenario='campus',scene_id='campus_full')),
                                   ('campus',dict(scene_id='garage_old')),
                                   ('forest',dict(scene_id='forest_unknown'))]:
            with self.assertRaises(ContractError):validate_scene_scenario(scenario,metadata)

    def test_nested_matrix_and_world_offset_preserve_all_surfaces(self):
        with tempfile.TemporaryDirectory() as temp:
            dae, world = Path(temp)/'mesh.dae', Path(temp)/'world.sdf'
            dae.write_text(DAE); world.write_text(WORLD)
            points, faces, instances, lines = parse_campus(dae, world_mesh_transform(world))
            np.testing.assert_allclose(points, [[12,20,31],[14,20,31],[12,22,31]])
            np.testing.assert_array_equal(faces, [[0,1,2]])
            self.assertEqual(len(instances), 1)
            self.assertEqual(instances[0]['groups'][0]['source_material'], 'visual_only')
            self.assertEqual(lines, 0)

    def test_visual_collision_mismatch_rejected(self):
        with tempfile.TemporaryDirectory() as temp:
            world = Path(temp)/'world.sdf'
            world.write_text(WORLD.replace('<visual>', '<visual><pose>1 0 0 0 0 0</pose>'))
            with self.assertRaises(ValueError): world_mesh_transform(world)

    def test_nonmetre_and_unimplemented_transform_rejected(self):
        with tempfile.TemporaryDirectory() as temp:
            dae = Path(temp)/'mesh.dae'
            for text in (DAE.replace('meter="1"', 'meter=".01"'), DAE.replace('<node id="child">', '<node id="child"><translate>0 0 0</translate>')):
                dae.write_text(text)
                with self.assertRaises(ValueError): parse_campus(dae, np.eye(4))

    def test_reflection_preserves_surface_orientation(self):
        with tempfile.TemporaryDirectory() as temp:
            dae = Path(temp)/'mesh.dae'; dae.write_text(DAE)
            reflection = np.diag([-1.,1.,1.,1.])
            _, faces, instances, _ = parse_campus(dae, reflection)
            np.testing.assert_array_equal(faces, [[0,2,1]])
            self.assertTrue(instances[0]['reflected_winding_corrected'])

    def test_write_ply_binary_and_no_overwrite(self):
        with tempfile.TemporaryDirectory() as temp:
            path = Path(temp)/'mesh.ply'
            xyz = np.array([[-5,-5,0],[5,-5,0],[5,5,0],[-5,5,0],[2,-5,0],[2,5,0],[2,5,3],[2,-5,3]],dtype=float)
            faces = np.array([[0,1,2],[0,2,3],[4,5,6],[4,6,7]])
            write_ply(path, xyz, faces)
            header = path.read_bytes().split(b'end_header\n', 1)[0].decode('ascii')
            self.assertIn('element vertex 8', header)
            self.assertIn('element face 4', header)
            with self.assertRaises(FileExistsError): write_ply(path,xyz,faces)

    def test_hashed_scene_contract_fails_closed(self):
        with tempfile.TemporaryDirectory() as temp:
            base = Path(temp)
            metadata = dict(scenario='campus', scene_id='campus-test', geometry_clipped=False,
                geometry_decimated=False, triangle_count=1, geometry_instance_count=1,
                sionna_from_gazebo_world='identity; metres; right-handed Z-up',
                bounds_min_m=[-1.,-1.,-1.],bounds_max_m=[1.,1.,1.],
                radio_material=dict(calibrated_measurement=False,type='concrete',surface_slab_thickness_m=.1))
            for key in ('source_dae','source_world','generated_ply','generated_xml'):
                path=base/key;path.write_text(key);metadata[key]=str(path);metadata[key+'_sha256']=sha256(path)
            path=base/'metadata.json';path.write_text(json.dumps(metadata))
            config=dict(scenario='campus',scene_id='campus-test',scene_path=metadata['generated_xml'],
                scene_metadata_path=str(path),scene_metadata_sha256=sha256(path),
                scene_bounds=dict(minimum=[-1.,-1.,-1.],maximum=[1.,1.,1.]))
            self.assertTrue(validate_campus_scene(config,metadata))
            bad=copy.deepcopy(config);bad['scene_bounds']['minimum']=[-1.,-1.]
            with self.assertRaises(ContractError):validate_campus_scene(bad,metadata)
            bad=copy.deepcopy(config);bad['scenario']='garage'
            with self.assertRaises(ContractError):validate_campus_scene(bad,metadata)
            Path(metadata['source_dae']).write_text('tampered')
            with self.assertRaises(ContractError):validate_campus_scene(config,metadata)


if __name__ == '__main__':
    unittest.main()
