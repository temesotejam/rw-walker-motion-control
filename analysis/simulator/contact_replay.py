"""Isolate passive-leg and sole-model errors using measured motion on a level floor.

The optional foot/heading servos are diagnostic constraints used on the PC.
The output is the ordinary MuJoCo trace; the hip has three free translations.
"""
import argparse
import csv
from dataclasses import replace
from functools import lru_cache
from pathlib import Path

import numpy as np

from fore_aft_trials import recorded_motion
from left_support_trial import NOMINAL
import pitch_machine_run as sim


@lru_cache(maxsize=6)
def drive_and_heading(decoded):
    with (decoded / 'timeseries.csv').open(encoding='utf-8-sig', newline='') as source:
        rows = [[float(row[name]) for name in ('t_test_ms', 'roller_applied_current_mA',
                                                'roller_battery_mV', 'gyro_heading_deg')]
                for row in csv.DictReader(source) if row['state_id'] == '3' and row['t_test_ms']
                and row['roller_applied_current_mA'] != '' and row['gyro_heading_deg'] != '']
    if not rows:
        raise ValueError(f'No synchronized wheel/heading rows in {decoded}')
    samples = np.array(rows)
    t, indices = np.unique(samples[:, 0]*.001, return_index=True)
    current, voltage, gyro_heading = samples[indices, 1:].T
    # The onboard gyro increases on a left turn, MuJoCo positive yaw turns right.
    yaw = -np.unwrap(np.deg2rad(gyro_heading-gyro_heading[0]))
    return t, current, float(voltage[0]*.001), yaw


def position_rate(t, samples, values, width):
    before, position, after = np.interp([t-width, t, t+width], samples, values)
    return position, (after-before)/(2.*width)


def heading_distance(trace):
    """Accumulate hip displacement along the instantaneous body-forward direction (mm)."""
    mid_yaw = .5*(trace[:-1, 3]+trace[1:, 3])
    distance = sim.gait.forward_distance(np.diff(trace[:, 4]), -np.diff(trace[:, 5]), mid_yaw)
    return np.r_[0., np.cumsum(distance)]


def configure_contact(model, soft_bearings, torsion_length_mm=0.):
    """Set joint-friction response and floor torsional-friction length (the latter in mm)."""
    if not np.isfinite(torsion_length_mm) or torsion_length_mm < 0.:
        raise ValueError('Torsional friction length must be nonnegative')
    for side in soft_bearings:
        if side not in sim.gait.FEET:
            raise ValueError(f'Unknown passive foot: {side}')
        hinge = model.joint(side+'_foot').dofadr[0]
        # Default dry-friction solver settings used by the original fixed-pitch model.
        model.dof_solref[hinge] = (.020, 1.)
        model.dof_solimp[hinge] = (.9, .95, .001, .5, 2.)
    if torsion_length_mm:
        # This plant has only sole spheres and the floor. Translational friction is unchanged.
        model.geom_condim[:] = 4
        model.geom_friction[:, 1] = torsion_length_mm*.001


def november_contact_hypothesis(model, _data, at, *, sliding_friction=.15):
    """Shared PC sensitivity case for a measured-pose replay or an autonomous run.

    Selected using two November walks: soften only the right bearing's friction
    constraint and give the sole 4 mm of torsional-friction length. This does
    not set the fore/aft joint, rear foot clearance, mass distribution, initial
    posture or wheel model. They stay separate hypotheses. Later floor changes
    in autonomous disturbance trials remain effective. The default sliding
    coefficient is a comparison setting; it was not measured on the real floor.
    """
    if at == 0.:
        if not np.isfinite(sliding_friction) or sliding_friction < 0.:
            raise ValueError('Sliding friction must be nonnegative')
        model.geom_friction[:, 0] = sliding_friction
        configure_contact(model, ('right',), 4.)


def replay(decoded, duration, cad, *, feet=(), heading=False, arm_mm=3., soft_bearings=(),
           rear_clearance=.8, rear_com=10., foot_stiffness=20., machine=None, contact_model=None,
           torsion_length_mm=0., measured_body='roll-pitch'):
    """Replay the applied current with the chosen measured torso angles as constraints.

    Measured feet/heading are interpolated offline, so this never estimates control
    performance. Altering softness changes joint-friction solver impedance only.
    """
    if not np.isfinite(duration) or duration < sim.SAMPLE:
        raise ValueError('Duration must include at least one simulated control interval')
    if measured_body not in ('roll-pitch', 'roll', 'none'):
        raise ValueError('measured_body must be roll-pitch, roll or none')
    if any(side not in sim.gait.FEET for side in feet) or not np.isfinite(foot_stiffness) or foot_stiffness <= 0.:
        raise ValueError('Invalid diagnostic foot or stiffness')
    # Compare the torso and feet on the sample/exposure clock where the RWLOG records it.
    t, roll, pitch, rate, ft, angles = recorded_motion(decoded, sensor_time=True, need_feet=bool(feet))
    td, current, volts, yaw = drive_and_heading(decoded)
    if duration > min(t[-1], td[-1])+.010 or (feet and duration > ft[-1]+.075):
        raise ValueError(f'Replay extends past the measurement in {decoded}')
    start_machine = NOMINAL if machine is None else machine
    machine = replace(start_machine, start_roll_deg=np.rad2deg(np.interp(0., t, roll)), voltage=volts,
                      free_pitch=True, roll_contact=True, wheel_model=sim.FIELD_WHEEL_MODEL,
                      rear_clearance_deg=rear_clearance, sagittal_com_mm=rear_com, bearing_arm_mm=arm_mm)

    class LoggedCurrent:
        def command(self, _, tick, *args):
            index = np.searchsorted(td, tick*sim.SAMPLE, side='right')-1
            return current[index] if index >= 0 else 0.

    def roll_ref(at):
        return np.interp(at, t, roll), np.interp(at, t, rate)

    def pitch_ref(at):
        return position_rate(at, t, pitch, .015)

    joints = []

    def constrain(model, data, at):
        if at == 0.:
            configure_contact(model, soft_bearings, torsion_length_mm)
            channels = [(side+'_foot', ft, angles[:, sim.gait.FEET.index(side)], foot_stiffness,
                         .08*np.sqrt(foot_stiffness/20.), .025) for side in feet]
            if heading:
                channels.append(('heading', td, yaw, 20., .14, .015))
            for name, times, observed, k, damping, width in channels:
                joint = model.joint(name)
                model.jnt_stiffness[joint.id] = k
                joints.append((joint.qposadr[0], joint.dofadr[0], times, observed, damping, width))
        if contact_model is not None:
            contact_model(model, data, at)
        for q, v, times, observed, damping, width in joints:
            target, target_rate = position_rate(at, times, observed, width)
            model.qpos_spring[q] = target
            model.dof_damping[v] = damping
            data.qfrc_applied[v] = damping*target_rate

    return sim.run(machine, sim.SELECTED, duration, cad, controller=LoggedCurrent(),
                   observed_roll=roll_ref if measured_body != 'none' else None,
                   observed_pitch=pitch_ref if measured_body == 'roll-pitch' else None,
                   replay_constraints=constrain)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('decoded', type=Path, help='directory with decoded RWLOG tables')
    parser.add_argument('output', type=Path, help='output trace (NPZ)')
    parser.add_argument('--cad', type=Path, default=sim.gait.plant.SOURCE)
    parser.add_argument('--duration', type=float, required=True)
    parser.add_argument('--measured-body', choices=('roll-pitch', 'roll', 'none'), default='roll-pitch',
                        help='torso angles imposed from the log; other angles evolve under simulated forces')
    parser.add_argument('--feet', nargs='*', choices=sim.gait.FEET, default=())
    parser.add_argument('--heading', action='store_true')
    parser.add_argument('--soft-bearings', nargs='*', choices=sim.gait.FEET, default=())
    parser.add_argument('--bearing-arm-mm', type=float, default=3.)
    parser.add_argument('--friction', type=float, default=NOMINAL.mu)
    parser.add_argument('--torsion-length-mm', type=float, default=0.)
    parser.add_argument('--november-contact', action='store_true',
                        help='use the right-bearing and finite contact-patch hypothesis from two November walks')
    p = parser.parse_args()
    if p.november_contact and (p.soft_bearings or p.torsion_length_mm or p.friction != NOMINAL.mu):
        parser.error('--november-contact sets the bearings, sliding friction and torsional length together')
    a = replay(p.decoded, p.duration, p.cad, feet=p.feet, heading=p.heading, measured_body=p.measured_body,
               soft_bearings=p.soft_bearings, arm_mm=p.bearing_arm_mm,
               torsion_length_mm=p.torsion_length_mm, machine=replace(NOMINAL, mu=p.friction),
               contact_model=november_contact_hypothesis if p.november_contact else None)
    np.savez_compressed(p.output, trace=a, columns=sim.FREE_PITCH_COLUMNS,
                        forward_mm=heading_distance(a), measured_body=p.measured_body,
                        measured_feet=np.asarray(p.feet, dtype=str), measured_heading=p.heading)
