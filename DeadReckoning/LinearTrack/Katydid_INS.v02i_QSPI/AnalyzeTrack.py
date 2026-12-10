#!/usr/bin/env python
"""Replay format-3 Katydid logs. Compatible with Python 2.7 and 3.

The measured track length is used only for optional scoring.
No third-party packages or connected hardware are needed.
"""
from __future__ import print_function
import argparse
import csv
import math
import re

G = 9.80665
DEG = math.pi / 180.0
BLOCK_US = 100000
LEAD_START_US = 2000000
LEAD_END_US = 5000000
MOTION_ACCEL_G = 0.030
MOTION_GYRO_DPS = 3.0
QUIET_ACCEL_RMS_G = 0.008
QUIET_GYRO_RMS_DPS = 0.25
MOTION_MARGIN_US = 250000
REST_BLOCKS = 5
MAX_GAP_US = 2500
PRIMARY_METHOD = 'tilt'
# Development-set quality advisory; retain every integrity-valid run.
END_SPEED_ADVISORY_MPS = 0.50


def add(a, b):
    return [x + y for x, y in zip(a, b)]


def sub(a, b):
    return [x - y for x, y in zip(a, b)]


def scale(v, factor):
    return [x * factor for x in v]


def dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def norm(v):
    return math.sqrt(dot(v, v))


def cross(a, b):
    return [a[1]*b[2] - a[2]*b[1],
            a[2]*b[0] - a[0]*b[2],
            a[0]*b[1] - a[1]*b[0]]


def unit(v):
    return scale(v, 1.0 / norm(v))


def mean(vectors):
    return [sum(values) / float(len(values)) for values in zip(*vectors)]


def vector_rms(vectors, center):
    return math.sqrt(sum(norm(sub(v, center))**2 for v in vectors) /
                     len(vectors))


def axis_sigma(vectors, center):
    return [math.sqrt(sum((v[i]-center[i])**2 for v in vectors) /
                      len(vectors)) for i in range(3)]


def rotate(q, v):
    """Rotate body coordinates into the initial body frame."""
    twice_cross = scale(cross(q[1:], v), 2.0)
    return add(add(v, scale(twice_cross, q[0])), cross(q[1:], twice_cross))


def multiply(q, r):
    return [q[0]*r[0] - dot(q[1:], r[1:])] + add(
        add(scale(r[1:], q[0]), scale(q[1:], r[0])),
        cross(q[1:], r[1:]))


def shortest_rotation(source, target):
    """Small rotation aligning the predicted gravity to the resting gravity."""
    a, b = unit(source), unit(target)
    scalar = 1.0 + dot(a, b)
    if scalar < 1e-6:
        raise ValueError("End gravity is opposite to the initial gravity")
    return unit([scalar] + cross(a, b))


def parse_capture(filename):
    """Read individual slot exports including scales and completion footer."""
    tracks = {}
    slot = None
    columns = None
    with open(filename, 'r') as stream:
        for line in stream:
            line = line.strip()
            if line.startswith('# slot='):
                slot = int(re.search(r'slot=(\d+)', line).group(1))
                if slot in tracks:
                    raise ValueError("Duplicate export of slot %d" % slot)
                if 'format_version=3' not in line:
                    raise ValueError("Expected full-rate format 3")
                tracks[slot] = {'samples': [], 'footer': None,
                                'verification': 'not recorded',
                                'revision': 'not recorded'}
                columns = None
            elif slot is not None and line.startswith('# accel_scale_code='):
                track = tracks[slot]
                track['gyro_scale'] = float(re.search(
                    r'gyro_dps_per_count=([0-9.]+)', line).group(1))
                track['accel_scale'] = float(re.search(
                    r'accel_g_per_count=([0-9.]+)', line).group(1))
            elif slot is not None and line.startswith('# CAPTURE_REVISION'):
                tracks[slot]['revision'] = line.split()[-1]
            elif slot is not None and line.startswith('# GYRO_VERIFY'):
                tracks[slot]['verification'] = line[2:]
            elif line.startswith('slot,t_edge_us,'):
                columns = next(csv.reader([line]))
            elif slot is not None and line.startswith('# COMPLETE'):
                tracks[slot]['footer'] = dict(
                    (key, int(value)) for key, value in
                    re.findall(r'(\w+)=(\d+)', line))
            elif columns and line and line[0].isdigit():
                row = dict(zip(columns, next(csv.reader([line]))))
                if int(row['slot']) != slot:
                    raise ValueError("Slot number changed inside CSV")
                track = tracks[slot]
                if int(row['flags']) & 6 != 6 or int(row['missed_drdy']):
                    track['sample_fault'] = True
                    continue
                gyro = [int(row[k])*track['gyro_scale']
                        for k in ('gx_count', 'gy_count', 'gz_count')]
                accel = [int(row[k])*track['accel_scale']
                         for k in ('ax_count', 'ay_count', 'az_count')]
                track['samples'].append((int(row['t_edge_us']), gyro, accel))
    return tracks


def make_blocks(samples):
    blocks = {}
    for sample in samples:
        blocks.setdefault(sample[0] // BLOCK_US, []).append(sample)
    return blocks


def block_statistics(samples):
    gyro = [s[1] for s in samples]
    accel = [s[2] for s in samples]
    gmean, amean = mean(gyro), mean(accel)
    return (gmean, amean, vector_rms(gyro, gmean),
            vector_rms(accel, amean))


def initial_reference(blocks):
    """Select the last continuous quiet part of the 2--5 s lead-in.

    Start from the last quiet block and extend backwards only while the
    pose and angular-rate mean remain stable. This excludes a button bump.
    """
    selected = []
    anchor = None
    for index in range(LEAD_END_US // BLOCK_US - 1,
                       LEAD_START_US // BLOCK_US - 1, -1):
        block = blocks.get(index, [])
        if len(block) < 20:
            if selected:
                break
            continue
        g, a, grms, arms = block_statistics(block)
        quiet = (grms <= QUIET_GYRO_RMS_DPS and
                 arms <= QUIET_ACCEL_RMS_G and abs(norm(a)-1.0) < 0.03)
        if anchor is not None:
            quiet = quiet and norm(sub(g, anchor[0])) < 0.25
            quiet = quiet and norm(sub(a, anchor[1])) < 0.008
        if not quiet:
            if selected:
                break
            continue
        if anchor is None:
            anchor = (g, a)
        selected[0:0] = block
    if len(selected) < 500:
        raise ValueError("No usable stationary lead-in after button press")
    return selected


def quiet_block(block, bias):
    if len(block) < 20:
        return False
    _, a, _, arms = block_statistics(block)
    return (vector_rms([s[1] for s in block], bias) <= QUIET_GYRO_RMS_DPS
            and arms <= QUIET_ACCEL_RMS_G and abs(norm(a)-1.0) < 0.03)


def detect_traversal(samples, blocks, bias, resting_accel):
    """Locate one traversal between confirmed stationary intervals.

    The track experiment contains one move after the five-second lead-in.
    High instantaneous accel/gyro
    excursions mark evidence of motion. A quiet block can be at a different
    tilt from the start, so a static gravity-vector change cannot by itself
    extend the move. Temporary quiet gaps inside the traversal are allowed.
    """
    evidence = []
    for index in sorted(blocks):
        if index * BLOCK_US < LEAD_END_US:
            continue
        block = blocks[index]
        if quiet_block(block, bias):
            continue
        for s in block:
            if (norm(sub(s[2], resting_accel)) > MOTION_ACCEL_G or
                    norm(sub(s[1], bias)) > MOTION_GYRO_DPS):
                evidence.append(s[0])
    if not evidence:
        return None
    start = max(LEAD_END_US, evidence[0] - MOTION_MARGIN_US)
    end = min(samples[-1][0], evidence[-1] + MOTION_MARGIN_US)
    first_block = start // BLOCK_US
    last_block = (end + BLOCK_US - 1) // BLOCK_US
    before = [blocks.get(i, []) for i in
              range(first_block-REST_BLOCKS, first_block)]
    after = [blocks.get(i, []) for i in
             range(last_block, last_block+REST_BLOCKS)]
    expanded_start = False
    if not all(quiet_block(b, bias) for b in before):
        # Include preparatory motion between the last confirmed quiet
        # interval and the threshold crossing.
        for index in range(first_block, LEAD_END_US // BLOCK_US - 1, -1):
            earlier = [blocks.get(i, []) for i in
                       range(index-REST_BLOCKS, index)]
            if all(quiet_block(b, bias) for b in earlier):
                start = index * BLOCK_US
                expanded_start = True
                break
        else:
            raise ValueError("No confirmed stationary interval before motion")
    if not all(quiet_block(b, bias) for b in after):
        raise ValueError("No confirmed stationary interval after motion")
    final_rest = [s for block in after for s in block]
    return start, end, final_rest, expanded_start


def attitude_history(samples, bias, start, end):
    """Integrate bias-corrected gyro using the individual DRDY intervals."""
    motion = [s for s in samples if start <= s[0] <= end]
    if len(motion) < 2:
        raise ValueError("Too few motion samples")
    q = [1.0, 0.0, 0.0, 0.0]
    previous_time = start
    previous_gyro = motion[0][1]
    history = []
    for timestamp, gyro, accel in motion:
        dt = (timestamp-previous_time)*1e-6
        rate = sub(scale(add(gyro, previous_gyro), 0.5), bias)
        delta = scale(rate, DEG*dt*0.5)
        q = unit(multiply(q, [1.0]+delta))
        history.append((timestamp, q, accel))
        previous_gyro, previous_time = gyro, timestamp
    return history


def displacement(history, resting_accel, start, end, tilt_correction=None):
    """Integrate acceleration and separately force zero final velocity.

    Applying a constant acceleration correction equivalent to the terminal
    velocity error gives the known-stop result. It does not use track length.
    For the optional tilt correction, distribute the end gravity alignment
    gradually over the motion interval (an offline endpoint constraint).
    """
    p = [0.0, 0.0, 0.0]
    v = [0.0, 0.0, 0.0]
    previous_time = start
    previous_accel = None
    duration = (end-start)*1e-6
    for timestamp, q, accel in history:
        if tilt_correction is not None:
            fraction = (timestamp-start)/float(end-start)
            correction = unit(add(scale([1., 0., 0., 0.], 1-fraction),
                                  scale(tilt_correction, fraction)))
            q = multiply(correction, q)
        linear = scale(sub(rotate(q, accel), resting_accel), G)
        dt = (timestamp-previous_time)*1e-6
        effective = (linear if previous_accel is None else
                     scale(add(previous_accel, linear), 0.5))
        dv = scale(effective, dt)
        p = add(p, scale(add(v, scale(dv, 0.5)), dt))
        v = add(v, dv)
        previous_time, previous_accel = timestamp, linear
    dt = (end-previous_time)*1e-6
    dv = scale(previous_accel, dt)
    p = add(p, scale(add(v, scale(dv, 0.5)), dt))
    v = add(v, dv)
    return p, v, sub(p, scale(v, duration/2.0))


def interpolate_vector(a, b, fraction):
    return add(scale(a, 1.0-fraction), scale(b, fraction))


def interpolate_quaternion(a, b, fraction):
    if dot(a, b) < 0:
        b = scale(b, -1.0)
    return unit(interpolate_vector(a, b, fraction))


def conjugate(q):
    return [q[0]] + scale(q[1:], -1.0)


def endpoint_attitudes(samples, bias_start, bias_end, resting, final_accel,
                       start, end):
    """Forward and backward gyro paths anchored to both rest gravity vectors.

    Gyro bias is interpolated between the observed stationary means. The
    final quaternion retains the forward yaw and corrects only its tilt.
    A backward integration then supplies the second attitude estimate.
    Blend the two in time. No magnetometer or track distance is used.
    """
    motion = [s for s in samples if start <= s[0] <= end]
    duration = float(end-start)
    forward = []
    increments = []
    q = [1., 0., 0., 0.]
    last_t, last_rate = start, motion[0][1]
    for timestamp, gyro, accel in motion:
        dt = (timestamp-last_t)*1e-6
        fraction = (0.5*(timestamp+last_t)-start)/duration
        bias = interpolate_vector(bias_start, bias_end, fraction)
        rate = sub(scale(add(gyro, last_rate), 0.5), bias)
        dq = unit([1.0]+scale(rate, DEG*dt*0.5))
        q = unit(multiply(q, dq))
        increments.append(dq)
        forward.append((timestamp, q, accel))
        last_t, last_rate = timestamp, gyro

    # Only tilt is observable at a stationary endpoint. Preserve forward yaw.
    correction = shortest_rotation(rotate(q, final_accel), resting)
    backward = [None]*len(forward)
    q = unit(multiply(correction, q))
    for i in range(len(forward)-1, -1, -1):
        backward[i] = q
        if i:
            q = unit(multiply(q, conjugate(increments[i])))

    combined = []
    disagreement = []
    peak_tilt = 0.0
    for (timestamp, qf, accel), qb in zip(forward, backward):
        fraction = (timestamp-start)/duration
        q = interpolate_quaternion(qf, qb, fraction)
        combined.append((timestamp, q, accel))
        disagreement.append(2*math.acos(min(1., abs(dot(qf, qb))))/DEG)
        up = unit(resting)
        peak_tilt = max(peak_tilt, math.acos(
            min(1., max(-1., dot(up, rotate(conjugate(q), up)))))/DEG)
    return combined, max(disagreement), peak_tilt


def endpoint_acceleration(history, resting, final_accel, start, end):
    """Correct a measured gradual change in the stationary acceleration.

    Both endpoints are expressed in the initial body frame after gravity
    alignment. Remove the interpolated difference. A constant residual
    acceleration is handled separately by the zero-velocity correction.
    A single pose cannot uniquely determine three-axis accelerometer bias.
    """
    delta = sub(rotate(history[-1][1], final_accel), resting)
    corrected = []
    for timestamp, q, accel in history:
        fraction = (timestamp-start)/float(end-start)
        body_error = rotate(conjugate(q), scale(delta, fraction))
        corrected.append((timestamp, q, sub(accel, body_error)))
    return corrected, delta


def quality_metrics(samples, start, end, bias, resting, final_bias,
                    forward_backward_deg, peak_tilt_deg, estimate, delta):
    """Distance-independent indicators; only data integrity and rest are gates."""
    motion = [s for s in samples if start <= s[0] <= end]
    return {
        'duration_s': (end-start)*1e-6,
        'gyro_peak_dps': max(norm(sub(x[1], bias)) for x in motion),
        'accel_peak_g': max(norm(sub(x[2], resting)) for x in motion),
        'gyro_bias_change_dps': norm(sub(final_bias, bias)),
        'attitude_disagreement_deg': forward_backward_deg,
        'peak_tilt_deg': peak_tilt_deg,
        'uncorrected_end_speed_mps': norm(estimate[1]),
        'end_accel_delta_mg': 1000.0*norm(delta)
    }


def analyze(track):
    samples = track['samples']
    footer = track['footer']
    if (not footer or track.get('sample_fault') or
            len(samples) != footer.get('records') or
            any(footer.get(k, 0) for k in
                ('coalesced_edges', 'i2c_failures', 'buffer_overruns'))):
        raise ValueError("Incomplete capture or missing IMU data")
    if (len(samples) < 2 or samples[0][0] > MAX_GAP_US or
            footer.get('records', 0) < 1 or
            samples[-1][0] < 20000000-MAX_GAP_US):
        raise ValueError("Capture does not cover the 20-second interval")
    if any(
            not 0 < b[0]-a[0] <= MAX_GAP_US
            for a, b in zip(samples, samples[1:])):
        raise ValueError("Nonmonotonic timestamps or gaps exceeding 2.5 ms")
    blocks = make_blocks(samples)
    lead = initial_reference(blocks)
    bias = mean([s[1] for s in lead])
    sigma = axis_sigma([s[1] for s in lead], bias)
    resting = mean([s[2] for s in lead])
    bad_bias = any(abs(x) > 0.25 for x in bias) or max(sigma) > 0.15
    result = {'bias': bias, 'sigma': sigma, 'bad_bias': bad_bias,
              'lead': (lead[0][0]*1e-6, lead[-1][0]*1e-6)}
    detected = detect_traversal(samples, blocks, bias, resting)
    if detected is None:
        result['static'] = True
        return result
    start, end, final_rest, expanded_start = detected
    history = attitude_history(samples, bias, start, end)
    final_accel = mean([s[2] for s in final_rest])
    final_bias = mean([s[1] for s in final_rest])
    final_sigma = axis_sigma([s[1] for s in final_rest], final_bias)
    if any(abs(x) > 0.25 for x in final_bias) or max(final_sigma) > 0.15:
        result['bad_bias'] = True
    both_ends, disagreement, peak_tilt = endpoint_attitudes(
        samples, bias, final_bias, resting, final_accel, start, end)
    bidirectional = displacement(both_ends, resting, start, end)
    drift_corrected, delta = endpoint_acceleration(
        both_ends, resting, final_accel, start, end)
    ramp = displacement(drift_corrected, resting, start, end)
    final_gravity = rotate(history[-1][1], final_accel)
    correction = shortest_rotation(final_gravity, resting)
    tilt_estimate = displacement(history, resting, start, end, correction)
    quality = quality_metrics(samples, start, end, bias, resting, final_bias,
                              disagreement, peak_tilt, tilt_estimate, delta)
    result.update({'static': False, 'expanded_start': expanded_start, 'window': (start*1e-6, end*1e-6),
                   'gyro': displacement(history, resting, start, end),
                   'tilt': tilt_estimate,
                   'bidirectional': bidirectional, 'ramp': ramp,
                   'final_bias': final_bias, 'quality': quality,
                   'tilt_residual_deg': 2*math.acos(min(1., abs(correction[0])))/DEG})
    return result


def vector_text(v):
    return '(' + ', '.join('%+.4f' % x for x in v) + ')'


def report_estimate(name, estimate):
    free, velocity, stop = estimate
    bearing = math.degrees(math.atan2(stop[0], stop[1])) % 360
    print('  %s: free m=%s, final v m/s=%s, ZUPT m=%s, bearing=%.1f deg' %
          (name, vector_text(free), vector_text(velocity), vector_text(stop), bearing))


def slot_list(text):
    return set(int(x) for x in text.split(',') if x)


METHODS = ('gyro', 'tilt', 'bidirectional', 'ramp')
METHOD_NAMES = {
    'gyro': 'Gyro',
    'tilt': 'End-tilt constrained',
    'bidirectional': 'Bidirectional attitude and gyro bias',
    'ramp': 'Bidirectional plus acceleration drift'
}


def sample_sd(values):
    if len(values) < 2:
        return 0.0
    center = sum(values)/float(len(values))
    return math.sqrt(sum((x-center)**2 for x in values)/(len(values)-1))


def median(values):
    values = sorted(values)
    n = len(values)
    return (values[n//2] if n % 2 else
            0.5*(values[n//2-1]+values[n//2]))


def summarize(name, scored):
    """All valid runs are always reported; optional two-sigma is descriptive."""
    if not scored:
        return
    errors = [error for slot, error in scored]
    absolute = [abs(error) for error in errors]
    center = sum(errors)/float(len(errors))
    sd = sample_sd(errors)
    print('%s: n=%d signed mean=%+.2f%% SD=%.2f%% MAE=%.2f%% '
          'median absolute=%.2f%% max absolute=%.2f%%' %
          (name, len(errors), center, sd, sum(absolute)/len(absolute),
           median(absolute), max(absolute)))
    # Pool orientation-aligned signed errors for equal-length repeated trials.
    # Eight or more trials are needed for this optional descriptive screen.
    if len(errors) >= 8 and sd > 0:
        flagged = [slot for slot, error in scored if abs(error-center) > 2*sd]
        retained = [abs(error) for slot, error in scored if slot not in flagged]
        print('  Descriptive >2 SD candidates: %s; screened MAE=%.2f%% (n=%d)' %
              (','.join(str(x) for x in flagged) or 'none',
               sum(retained)/len(retained), len(retained)))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('capture', help='CoolTerm format-3 text file')
    parser.add_argument('--distance-ft', type=float, default=None)
    parser.add_argument('--forward-slots', default='', type=slot_list,
                        help='Comma-separated slots whose reference is negative Y')
    parser.add_argument('--reverse-slots', default='', type=slot_list,
                        help='Comma-separated slots whose reference is positive Y')
    args = parser.parse_args()
    if args.distance_ft is not None and args.distance_ft <= 0:
        parser.error('Distance must be positive')
    if set(args.forward_slots) & set(args.reverse_slots):
        parser.error('A slot cannot be both forward and reverse')
    scores = dict((method, []) for method in METHODS)
    print('Primary estimator: %s' % METHOD_NAMES[PRIMARY_METHOD])
    tracks = parse_capture(args.capture)
    if not tracks:
        parser.error('No format-3 tracks found')
    for slot, track in sorted(tracks.items()):
        print('Slot %d (capture %s): %s' %
              (slot, track['revision'], track['verification']))
        try:
            result = analyze(track)
        except ValueError as error:
            print('  INVALID:', error)
            continue
        print('  Lead-in %.2f-%.2f s; gyro bias dps=%s; sigma=%s' %
              (result['lead'][0], result['lead'][1],
               vector_text(result['bias']), vector_text(result['sigma'])))
        if result['bad_bias']:
            print('  WARNING: anomalous residual gyro bias/noise; diagnostic only')
        if result['static']:
            print('  No traversal detected')
            continue
        print('  Motion window %.3f-%.3f s; endpoint tilt mismatch %.3f deg' %
              (result['window'][0], result['window'][1],
               result['tilt_residual_deg']))
        if result['expanded_start']:
            print('  Start extended to the preceding confirmed quiet interval')
        print('  Final gyro bias dps=%s' % vector_text(result['final_bias']))
        print('  Capture quality:')
        for key, value in sorted(result['quality'].items()):
            print('    %s=%.4f' % (key, value))
        if result['quality']['uncorrected_end_speed_mps'] > END_SPEED_ADVISORY_MPS:
            print('  ADVISORY: uncorrected end speed exceeds 0.50 m/s; retained')
        for method in METHODS:
            report_estimate(METHOD_NAMES[method], result[method])
        if (not result['bad_bias'] and args.distance_ft is not None and
                slot in (set(args.forward_slots) | set(args.reverse_slots))):
            reference = args.distance_ft*0.3048
            sign = -1 if slot in args.forward_slots else 1
            for method in METHODS:
                error = (sign*result[method][2][1]-reference)/reference*100
                scores[method].append((slot, error))
                print('  %s signed along-track error: %+.2f%%' % (method, error))
    for method in METHODS:
        summarize(METHOD_NAMES[method], scores[method])
    primary_scores = scores[PRIMARY_METHOD]
    summarize('Primary forward only', [(slot, error) for slot, error
                                       in primary_scores if slot in args.forward_slots])
    summarize('Primary reverse only', [(slot, error) for slot, error
                                       in primary_scores if slot in args.reverse_slots])


if __name__ == '__main__':
    main()
