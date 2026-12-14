import numpy as np


def floor_point(camera, x, y, width, height):
    """Intersect the rendered camera ray with the arena plane, using top-origin pixels."""
    if width <= 0 or height <= 0:
        return None
    forward = np.asarray(camera.forward,dtype=float)
    up = np.asarray(camera.up,dtype=float)
    right = np.cross(forward,up)
    origin = np.asarray(camera.pos,dtype=float).copy()
    span = camera.frustum_top-camera.frustum_bottom
    horizontal = camera.frustum_center+(x/width-.5)*span*width/height
    vertical = camera.frustum_top-y/height*span
    offset = horizontal*right+vertical*up
    if camera.orthographic:
        origin += offset
        direction = forward
    else:
        direction = camera.frustum_near*forward+offset
    if direction[2]>=-1e-9:
        return None
    time = -origin[2]/direction[2]
    return (origin+time*direction)[:2] if time>=0 else None
