"""Sampled native truth audit, independent of the controller's tape estimate."""


def tape_stop(samples, state, far_edge_s, tire_reach_m, direction):
    """Separate initial release/coast from any later creep toward the tape.

    Samples contain simulation time, command state/reason and physical truth
    position/speed. Rest uses a 0.03 m/s threshold, not exact mechanical rest.
    Positive overshoot is beyond the far edge in the direction of travel.
    """
    phase = [row for row in samples if row['state'] == state]
    if not phase:
        return None
    release = phase[0]
    rest = next((row for row in phase if row['speed'] < .03), None)
    creep_s = 0.
    pulses = 0
    previous_creep = False
    for row, following in zip(samples, samples[1:]):
        creep = row['state'] == state and row['reason'] == 'creep beyond tape far edge'
        if creep:
            creep_s += following['t'] - row['t']
            pulses += not previous_creep
        previous_creep = creep
    return dict(
        release_time_s=release['t'], release_position_s_m=release['s'],
        release_speed_mps=release['speed'], rest_speed_threshold_mps=.03,
        first_rest_time_s=None if rest is None else rest['t'],
        initial_coast_distance_m=None if rest is None else direction * (rest['s'] - release['s']),
        first_rest_far_edge_overshoot_m=None if rest is None else
        direction * (rest['s'] + direction * tire_reach_m - far_edge_s),
        creep_command_duration_s=creep_s, creep_command_pulses=pulses,
        scope='Command-tick sampled physical truth; creep requests do not establish real minimum-duty motion.')
