"""Pictures of the whole fleet from a running simulation (scripts/capture.sh; off unless run.sh got CAPTURE=1).

The simulation loop looks for runs/capture.json {view, out}. For a picture it pauses the simulation, renders the view
with the path tracer until all samples are in, with automatic exposure, and goes on in the run's own render mode. The camera is
at an azimuth and a distance from the middle of the robots and looks at a point between them."""
import json
import math
import os

import numpy as np

RUNS = os.path.normpath(os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'runs'))
REQUEST = os.path.join(RUNS, 'capture.json')
SAMPLES, PER_FRAME = 1024, 32
QUALITY = {'/rtx/rendermode': 'PathTracing', '/rtx/pathtracing/spp': PER_FRAME, '/rtx/pathtracing/totalSpp': SAMPLES,
           '/rtx/pathtracing/maxBounces': 6, '/rtx/pathtracing/optixDenoiser/enabled': True,
           '/rtx/post/histogram/enabled': True}


def robots(stage, humanoids):
    """World positions of the rovers' chassis and the humanoids."""
    from omni.physx import get_physx_interface
    from pxr import UsdPhysics
    at = [np.asarray(h.view.get_world_poses()[0], float).reshape(-1)[:3] for h in humanoids]
    for prim in stage.Traverse():
        if prim.GetName() == 'Body_Chassis' and prim.HasAPI(UsdPhysics.RigidBodyAPI):
            pose = get_physx_interface().get_rigidbody_transformation(str(prim.GetPath()))
            if pose['ret_val']:
                at.append(np.array(pose['position'], float))
    return np.array(at)


TARGET = {}   # render product and its reader, kept for the next picture


def picture(app, stage, humanoids, view, out):
    import carb
    import omni.replicator.core as rep
    import omni.timeline
    from PIL import Image
    from pxr import Gf, UsdGeom

    def ground(x, y):   # terrain and rocks, not the robots
        z = humanoids[0].ground_below(np.array([[x, y]], float), float(middle[2]) + 40.0)[0]
        return z if np.isfinite(z) else middle[2]

    azimuth, distance, height, fov, look, width, height_px = view
    middle = robots(stage, humanoids).mean(0)
    eye = middle[:2] + distance * np.array([math.cos(math.radians(azimuth)), math.sin(math.radians(azimuth))])
    eye = Gf.Vec3d(*map(float, eye), float(ground(*eye) + height))
    target = Gf.Vec3d(float(middle[0]), float(middle[1]), float(ground(*middle[:2]) + look))

    camera = UsdGeom.Camera.Define(stage, '/World/CaptureCamera')
    aperture = 36.0
    camera.CreateHorizontalApertureAttr(aperture)
    camera.CreateVerticalApertureAttr(aperture * height_px / width)
    camera.CreateFocalLengthAttr(aperture / (2.0 * math.tan(math.radians(fov) / 2.0)))
    camera.CreateClippingRangeAttr(Gf.Vec2f(0.05, 5000.0))
    camera.MakeMatrixXform().Set(Gf.Matrix4d().SetLookAt(eye, target, Gf.Vec3d(0, 0, 1)).GetInverse())

    settings, timeline = carb.settings.get_settings(), omni.timeline.get_timeline_interface()
    before = {k: settings.get(k) for k in QUALITY}
    timeline.pause()
    if (width, height_px) not in TARGET:
        product = rep.create.render_product('/World/CaptureCamera', (width, height_px))
        rgb = rep.AnnotatorRegistry.get_annotator('rgb')
        rgb.attach([product])
        TARGET[width, height_px] = product, rgb
    product, rgb = TARGET[width, height_px]
    product.hydra_texture.set_updates_enabled(True)
    try:
        for k, v in QUALITY.items():
            settings.set(k, v)
        rep.orchestrator.step(rt_subframes=SAMPLES // PER_FRAME + 20, delta_time=0.0, pause_timeline=False)
        Image.fromarray(np.asarray(rgb.get_data())[:, :, :3].astype(np.uint8)).save(out + '.part', 'PNG')
        os.replace(out + '.part', out)
    finally:
        product.hydra_texture.set_updates_enabled(False)   # costs nothing until the next picture
        for k, v in before.items():
            if v is not None:
                settings.set(k, v)
        app.update()
        timeline.play()


class Capture:
    """Call once per loop: handles a waiting request."""

    def __init__(self, app, stage, humanoids):
        self.args, self.n = (app, stage, humanoids), 0
        if os.path.exists(REQUEST):
            os.remove(REQUEST)

    def __call__(self):
        self.n += 1
        if self.n % 10 or not os.path.exists(REQUEST):
            return
        with open(REQUEST) as f:
            request = json.load(f)
        os.remove(REQUEST)
        try:
            picture(*self.args, request['view'], os.path.join(RUNS, request['out']))
        except Exception as e:   # a picture must not end a run
            print(f'[marslab.capture] ERROR: {e!r}', flush=True)
            with open(os.path.join(RUNS, request['out'] + '.error'), 'w') as f:
                f.write(repr(e))
