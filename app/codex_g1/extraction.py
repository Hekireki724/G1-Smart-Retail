"""Shelf-relative limits for a compliant two-palm pick. All distances in metres."""
from math import cos, sin
from .shelf_stock import FRONT_INSET, UPPER_DECK_Z

def ease(x):
    u = max(0., min(1., x))
    return u*u*(3.-2.*u)


def load_profile(age):
    """Load the hands first. Remove the initial TCP bias during withdrawal only."""
    return ease(age/.24), 1.-ease((age-1.15)/1.15)


def shelf_target(center, base, stock):
    """Constrain the carry pose until the *base* has actually backed away.

    The unconstrained chest pose can reach forward again after a clean pull.
    Use the known front plane and nominal approach normal, not the oscillating
    torso yaw. Fade both constraints while retreating, then forget the rack.
    """
    x,y,yaw = stock['pick_dock']
    nx,ny = cos(yaw),sin(yaw)
    retreat = (x-base[0])*nx + (y-base[1])*ny
    if retreat >= .21:
        return False
    weight = 1.-ease((retreat-.055)/.155)
    _,depth,height = stock['size']
    px,py,_ = stock['pick_center']
    # Keep rear face ahead of the price rail, including a wrist tracking margin.
    ahead = (center[0]-px)*nx + (center[1]-py)*ny
    excess = max(0., ahead + FRONT_INSET + depth + .051)
    center[0] -= weight*excess*nx
    center[1] -= weight*excess*ny
    # The light strip is 39 mm below the shelf centre. Leave 36 mm for
    # the printed tag, tilt, and tracking error, even at a short dock.
    ceiling = UPPER_DECK_Z-.039-.036-height/2
    center[2] -= weight*max(0.,center[2]-ceiling)
    return True
