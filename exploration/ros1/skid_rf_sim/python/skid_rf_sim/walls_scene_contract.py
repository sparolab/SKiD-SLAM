"""Opt-in two-wall asset validation only; not an RF/navigation algorithm."""
from pathlib import Path
import xml.etree.ElementTree as ET

from .ipc_contract import ContractError

PROFILE = 'flat_fixed_anchor_two_walls_v1'
BOXES = [
    dict(name='ground', center=[0., 0., -.1], size=[1000., 1000., .2]),
    dict(name='wall_1', center=[-8., 0., 2.], size=[1., 50., 4.]),
    dict(name='wall_2', center=[8., 5., 2.25], size=[1., 56., 4.5]),
    dict(name='west_feature_1', center=[-30., -6., 1.2], size=[3., 1.5, 2.4]),
    dict(name='west_feature_2', center=[-19., 7., .9], size=[1., 2.6, 1.8]),
    dict(name='east_feature_1', center=[30., 8., 1.4], size=[2.4, 1.2, 2.8]),
    dict(name='east_feature_2', center=[19., -9., 1.1], size=[1.4, 3.4, 2.2]),
    dict(name='central_feature_1', center=[-2., 9., 1.5], size=[2., 3., 3.]),
    dict(name='central_feature_2', center=[3., -7., 1.], size=[1.5, 2., 2.]),
]


def exact_mesh():
    vertices, faces = [], []
    triangles = ((0,2,1),(0,3,2),(4,5,6),(4,6,7),(0,1,5),(0,5,4),
                 (1,2,6),(1,6,5),(2,3,7),(2,7,6),(3,0,4),(3,4,7))
    for box in BOXES:
        x,y,z = box['center']; a,b,c = [v/2 for v in box['size']]; offset=len(vertices)
        vertices.extend([(x-a,y-b,z-c),(x+a,y-b,z-c),(x+a,y+b,z-c),(x-a,y+b,z-c),
                         (x-a,y-b,z+c),(x+a,y-b,z+c),(x+a,y+b,z+c),(x-a,y+b,z+c)])
        faces.extend(tuple(i+offset for i in tri) for tri in triangles)
    return vertices, faces


def validate_world(path):
    world = ET.parse(path).getroot().find('world')
    if world is None or len(world.findall('.//collision')) != len(BOXES):
        raise ContractError('Wall scene collider count mismatch')
    if {m.get('name') for m in world.findall('model')} != {b['name'] for b in BOXES}|{'anchor_1'}:
        raise ContractError('Wall scene unexpected model')
    for box in BOXES:
        model=world.find("model[@name='%s']" % box['name'])
        links=model.findall('link'); colliders=model.findall('.//collision')
        if (model.findtext('static')!='true' or len(links)!=1 or len(colliders)!=1
            or [float(v) for v in model.findtext('pose').split()]!=box['center']+[0.,0.,0.]
            or [float(v) for v in colliders[0].findtext('geometry/box/size').split()]!=box['size']
            or links[0].find('pose') is not None or colliders[0].find('pose') is not None):
            raise ContractError('Wall collision geometry mismatch: '+box['name'])
    anchor=world.find("model[@name='anchor_1']")
    if (anchor.findtext('static')!='true' or anchor.findall('.//collision')
        or [float(v) for v in anchor.findtext('pose').split()]!=[0.,0.,2.,0.,0.,0.]):
        raise ContractError('Wall anchor must be fixed visual-only at declared installation')
    if world.findall('.//plugin'):
        raise ContractError('Wall world must not contain controller/pose plugins')
    return True


def validate(config, metadata):
    from .scene_contract import sha256
    if (config.get('scenario')!='flat_fixed_anchor' or metadata.get('scenario')!='flat_fixed_anchor'
        or any(v!=PROFILE for v in (config.get('scene_id'), config.get('geometry_profile'),
                                    metadata.get('scene_id'), metadata.get('geometry_profile')))):
        raise ContractError('Wall scene profile mismatch')
    if sha256(config['scene_metadata_path'])!=config.get('scene_metadata_sha256'):
        raise ContractError('Wall metadata SHA-256 mismatch')
    for key in ('source_world','generated_xml','generated_ply'):
        if sha256(metadata[key])!=metadata.get(key+'_sha256'):
            raise ContractError('Wall asset SHA-256 mismatch: '+key)
    if Path(config['scene_path']).resolve()!=Path(metadata['generated_xml']).resolve():
        raise ContractError('Wall XML identity mismatch')
    validate_world(metadata['source_world'])
    if (metadata.get('collision_boxes')!=BOXES or metadata.get('geometry_instance_count')!=len(BOXES)
        or metadata.get('geometry_clipped') is not False or metadata.get('geometry_decimated') is not False
        or metadata.get('sionna_from_gazebo_world')!='identity; metres; right-handed Z-up'):
        raise ContractError('Wall exact collision metadata mismatch')
    verts,faces=exact_mesh()
    if metadata.get('vertex_count')!=len(verts) or metadata.get('triangle_count')!=len(faces):
        raise ContractError('Wall mesh count mismatch')
    rows=Path(metadata['generated_ply']).read_text().splitlines(); end=rows.index('end_header')
    header=[r for r in rows[:end] if not r.startswith('comment ')]
    if header!=['ply','format ascii 1.0',f'element vertex {len(verts)}','property float x','property float y',
                'property float z',f'element face {len(faces)}','property list uchar int vertex_indices']:
        raise ContractError('Wall PLY format mismatch')
    if ([tuple(map(float,r.split())) for r in rows[end+1:end+1+len(verts)]]!=verts
        or [tuple(map(int,r.split())) for r in rows[end+1+len(verts):]]!=[(3,)+f for f in faces]):
        raise ContractError('Wall PLY differs from Gazebo geometry')
    scene=ET.parse(metadata['generated_xml']).getroot(); shapes=scene.findall('shape')
    if (len(shapes)!=1 or shapes[0].get('type')!='ply' or shapes[0].find('transform') is not None
        or (Path(metadata['generated_xml']).parent/shapes[0].find("string[@name='filename']").get('value')).resolve()
        !=Path(metadata['generated_ply']).resolve()):
        raise ContractError('Wall XML mesh reference mismatch')
    bsdf=scene.find('bsdf')
    if (bsdf is None or bsdf.get('type')!='itu-radio-material'
        or bsdf.find("string[@name='type']").get('value')!='concrete'
        or float(bsdf.find("float[@name='thickness']").get('value'))!=.1
        or shapes[0].find('ref').get('id')!=bsdf.get('id')
        or metadata.get('radio_material')!={'type':'concrete','surface_slab_thickness_m':.1,'calibrated_measurement':False}):
        raise ContractError('Wall uncalibrated RF material changed')
    if (config.get('scene_bounds',{}).get('minimum')!=[-500.,-500.,-.2]
        or config.get('scene_bounds',{}).get('maximum')!=[500.,500.,4.5]
        or metadata.get('bounds_min_m')!=[-500.,-500.,-.2] or metadata.get('bounds_max_m')!=[500.,500.,4.5]):
        raise ContractError('Wall bounds mismatch')
    radio=config['radios']['anchor_1']
    if (config.get('fixed_radio_ids')!=['anchor_1'] or config.get('active_robot_ids')!=['robot1','robot2']
        or radio.get('source_type')!='fixed_anchor' or radio.get('fixed_position')!=[0.,0.,2.]
        or radio.get('fixed_orientation_sionna')!=[0.,0.,0.] or radio.get('verify_gazebo_model_name')!='anchor_1'
        or metadata.get('fixed_anchor')!={'id':'anchor_1','position':[0.,0.,2.],'orientation':[0.,0.,0.]}):
        raise ContractError('Wall RF installation differs from physical anchor')
    return True
