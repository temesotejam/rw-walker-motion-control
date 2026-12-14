"""PC plant for the post-change AtomS3CAM. +X right, +Y rearward, +Z up at hinge.
Input angles in radians after IMU mount correction. Increasing leg angle = forward.
"""
from dataclasses import dataclass

import mujoco as mj
import numpy as np

from mount45_cad import suspension
import roll_stride_physics as plant

SIDES = ('left', 'right')
M, LEG = .2311, .0169
TORSO = M - 2*LEG
R, CZ = 150.5, 67.09089
HIP = np.sqrt(R**2-5**2)-CZ
PHOTO = suspension()['photo_xyz_mm']
# Normalized COM tensors for the locked rotor and the two moving limbs.
# mount45_cad.identify regenerates these fields without redistributing the mesh.
CAD = {
    'body_unit_m2': [[0.0007821671404, -1.480286999e-8, -4.104753924e-8],
                       [-1.480286999e-8, 0.001021214442, 0.0001073204298],
                       [-4.104753924e-8, 0.0001073204298, 0.0006615970172]],
    'left_centre_mm': [-40.16834568, 14.8247039, -43.88499609],
    'left_unit_m2': [[0.001109965553, 0.00009017872033, 0.0002451340392],
                       [0.00009017872033, 0.0008726645284, -0.0002501079217],
                       [0.0002451340392, -0.0002501079217, 0.0005047851583]],
    'right_centre_mm': [40.1673372, 14.8247039, -43.88499609],
    'right_unit_m2': [[0.001110031428, -0.00009019474763, -0.0002451782888],
                       [-0.00009019474763, 0.0008727302313, -0.0002501477109],
                       [-0.0002451782888, -0.0002501477109, 0.0005048535196]],
}


@dataclass(frozen=True)
class Plant:
    x: float = 0.   # unverified sideways bias in mm
    y: float = PHOTO[1]
    z: float = PHOTO[2]
    friction: float = .35
    unloaded_mNm: float = 1.5
    load_arm_mm: float = 3.
    rear_retreat_mm: float = 0.   # sensitivity of effective rear contact, not a CAD change
    rear_deg: float = .4
    stop_deg: float = 5.
    dt: float = .0005
    stations: int = 17
    roll_offset_deg: float = 0.
    pitch_offset_deg: float = 0.

    def parts(self, cad=CAD):
        legs = [np.asarray(cad[s+'_centre_mm']) for s in SIDES]
        body = (M*np.array([self.x, self.y, self.z])-LEG*sum(legs))/TORSO
        return {s: (mass, .001*c, np.asarray(cad[s+'_unit_m2']))
                for s, mass, c in zip((*SIDES, 'body'), (LEG, LEG, TORSO), [*legs, body])}

    def build(self, cad=CAD):
        arcs = {s: dict(center_x_mm=0., center_z_mm=CZ, radius_mm=R, y_extrema_mm=(-27., 27.),
                        profile_points_mm=[(x, 0.) for x in span])
                for s, span in zip(SIDES, ((-45., -5.), (5., 45.)))}
        loss = .001*self.unloaded_mNm
        model = plant.build(self.parts(cad), arcs, self.dt, self.stations, self.friction, 0., .00015, 1.,
                            HIP+self.z, True, loss, loss, free_pitch=True, sagittal_com_mm=self.y,
                            rear_clearance_deg=self.rear_deg, forward_stop_deg=self.stop_deg,
                            lateral_com_mm=self.x, rear_contact_retreat_mm=self.rear_retreat_mm,
                            total_mass_kg=M, hip_height_mm=HIP)
        model.geom_condim[:] = 4
        model.geom_friction[:, 1] = .004
        return model

    def height(self, roll, pitch=0., left=0., right=0.):
        """Exact continuous sole envelope. Return COM height and L minus R floor gap (mm)."""
        s, c = np.sin(roll), np.cos(roll)

        def vertical(a, x, y, z):
            return -s*x + c*(np.sin(a)*y+np.cos(a)*z)

        def lowest(a, lo, hi):
            x = np.clip(R*s/np.hypot(s, c*np.cos(a)), lo, hi)
            edge = np.where(np.sin(a) >= 0., -27., 27.-self.rear_retreat_mm)
            return vertical(a, x, edge, CZ-np.sqrt(R*R-x*x))

        l, r = pitch-left, pitch-right
        hl, hr = lowest(l, -45., -5.), lowest(r, 5., 45.)
        # Aligned COM includes both legs already. Add only their changes in height.
        y, z = CAD['left_centre_mm'][1:]
        def leg(a):
            return vertical(a, 0., y, z)
        cg = vertical(pitch, self.x, self.y, self.z) + LEG/M*(leg(l)+leg(r)-2*leg(pitch))
        return cg-np.minimum(hl, hr), hl-hr

    def potential(self, *pose):
        """Gravity in mJ relative to aligned upright on a flat plane."""
        return M*plant.GRAVITY*(self.height(*pose)[0]-HIP-self.z)

    def inertia(self, cad=CAD, contact_x_mm=5.):
        """Locked, aligned assembly about a floor line (Y) through one inner edge."""
        return sum(m*(j[1,1]+(p[0]-.001*contact_x_mm)**2+(p[2]+HIP*.001)**2)
                   for m,p,j in self.parts(cad).values())


def verify(stl=None):
    if stl:
        from mount45_cad import identify
        updated = identify(stl)
        for key, value in CAD.items():
            np.testing.assert_allclose(updated[key], value, atol=1e-10, rtol=1e-8)
    for p in (Plant(), Plant(x=-1.5, y=13., z=21.)):
        m = p.build()
        d = mj.MjData(m)
        np.testing.assert_allclose(m.body_mass.sum(), M)
        for s in SIDES:
            np.testing.assert_allclose(m.body(s).mass[0], LEG)
        for pose in [(0,0,0,0), (8,0,4,0), (-4,-1,0,2), (2,1,5,3)]:
            angles = np.deg2rad(pose)
            for j, q in zip(('roll','body_pitch','left_foot','right_foot'),angles):
                d.joint(j).qpos[0] = q
            mj.mj_forward(m, d)
            if not any(pose):
                np.testing.assert_allclose(1000*d.subtree_com[0,2], HIP+p.z, atol=1e-6)
                np.testing.assert_allclose(1000*(d.subtree_com[0]-d.body('hip').xpos),
                                           [p.x,p.y,p.z], atol=1e-6)
            h = 1000*(d.subtree_com[0,2]-np.min(d.geom_xpos[1:,2]-m.geom_size[1:,0]))
            # 2.5 mm sampling on an R150.5 arc, plus spherical pad error.
            np.testing.assert_allclose(h, p.height(*angles)[0], atol=.006)
    p = Plant()
    np.testing.assert_allclose(p.potential(np.deg2rad(8)), 1.135943, atol=2e-5)
    np.testing.assert_allclose(p.height(.08, .01, .05, 0)[0], p.height(-.08, .01, 0, .05)[0])


if __name__ == '__main__':
    import argparse
    from pathlib import Path
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--verify-stl', type=Path)
    verify(parser.parse_args().verify_stl)
    print('checks passed, floor-axis inertia kg m^2', Plant().inertia())
