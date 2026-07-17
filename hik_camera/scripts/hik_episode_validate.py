#!/usr/bin/env python3
"""Validate the deterministic data contract of a Hik camera MCAP episode."""

import argparse
import collections
import hashlib
import json
import pathlib
import sys

from rclpy.serialization import deserialize_message
import rosbag2_py
from rosidl_runtime_py.utilities import get_message


def stamp_ns(header):
    return header.stamp.sec * 1_000_000_000 + header.stamp.nanosec


def fail(errors, text):
    errors.append(text)


def sha256(path):
    digest = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(8 * 1024 * 1024), b''):
            digest.update(block)
    return digest.hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('episode', help='Episode directory created by hik_episode_record')
    parser.add_argument('--min-frames', type=int, default=1)
    parser.add_argument('--max-incomplete-burst-rate', type=float, default=0.0)
    parser.add_argument('--expected-rate', type=float, default=0.0)
    parser.add_argument('--rate-tolerance', type=float, default=0.02)
    args = parser.parse_args()

    episode = pathlib.Path(args.episode).resolve()
    manifest_path = episode / 'manifest.json'
    bag_path = episode / 'bag'
    if not manifest_path.is_file() or not bag_path.is_dir():
        sys.exit('episode must contain manifest.json and bag/')
    manifest = json.loads(manifest_path.read_text(encoding='utf-8'))
    prefixes = manifest['camera_prefixes']
    errors = []
    checksum_path = episode / 'checksums.sha256'
    if not checksum_path.is_file():
        fail(errors, 'missing checksums.sha256')
    else:
        for line in checksum_path.read_text(encoding='utf-8').splitlines():
            expected, relative = line.split('  ', 1)
            path = episode / relative
            if not path.is_file():
                fail(errors, f'checksum target missing: {relative}')
            elif sha256(path) != expected:
                fail(errors, f'checksum mismatch: {relative}')

    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(bag_path), storage_id='mcap'),
        rosbag2_py.ConverterOptions('', ''))
    type_map = {x.name: x.type for x in reader.get_all_topics_and_types()}
    expected_types = manifest['topics']
    for topic, expected in expected_types.items():
        if type_map.get(topic) != expected:
            fail(errors, f'{topic}: expected type {expected}, got {type_map.get(topic)}')

    suffixes = ('/image_raw', '/camera_info', '/metadata')
    topic_camera = {
        prefix + suffix: (prefix, suffix) for prefix in prefixes for suffix in suffixes
    }
    states = {}
    for prefix in prefixes:
        states[prefix] = {
            'counts': collections.Counter(), 'records': collections.defaultdict(dict),
            'last_stamps': {}, 'last_capture': None, 'last_device': None,
            'serials': set(), 'names': set(), 'first_format': None, 'triggers': [],
        }
    trigger_members = collections.defaultdict(set)
    device_times = collections.defaultdict(list)
    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic not in topic_camera:
            continue
        prefix, suffix = topic_camera[topic]
        state = states[prefix]
        message = deserialize_message(data, get_message(type_map[topic]))
        stamp = stamp_ns(message.header)
        last_stamp = state['last_stamps'].get(suffix)
        if last_stamp is not None and stamp <= last_stamp:
            fail(errors, f'{prefix}{suffix}: non-monotonic ROS stamp')
        state['last_stamps'][suffix] = stamp
        state['counts'][suffix] += 1
        if suffix == '/image_raw':
            state['records'][stamp]['image'] = (
                message.width, message.height, message.encoding)
        elif suffix == '/camera_info':
            state['records'][stamp]['info'] = (message.width, message.height)
        else:
            state['records'][stamp]['metadata'] = (
                message.width, message.height, message.encoding, message.trigger_index)
            state['serials'].add(message.camera_serial)
            state['names'].add(message.camera_name)
            state['first_format'] = state['first_format'] or (
                message.width, message.height, message.encoding)
            if (state['last_capture'] is not None and
                    message.capture_sequence <= state['last_capture']):
                fail(errors, f'{prefix}: non-monotonic capture_sequence')
            if (state['last_device'] is not None and
                    message.device_timestamp_ns <= state['last_device']):
                fail(errors, f'{prefix}: non-monotonic device timestamp')
            state['last_capture'] = message.capture_sequence
            state['last_device'] = message.device_timestamp_ns
            state['triggers'].append(message.trigger_index)
            trigger_members[message.trigger_index].add(prefix)
            device_times[message.trigger_index].append(message.device_timestamp_ns)

    summary = {'schema_version': 1, 'camera_count': len(prefixes), 'cameras': {}}
    nonzero_ranges = [
        [trigger for trigger in states[prefix]['triggers'] if trigger != 0]
        for prefix in prefixes
    ]
    if any(not values for values in nonzero_ranges):
        common_first, common_last = 1, 0
    else:
        common_first = max(min(values) for values in nonzero_ranges)
        common_last = min(max(values) for values in nonzero_ranges)
    for prefix in prefixes:
        state = states[prefix]
        counts = tuple(state['counts'][suffix] for suffix in suffixes)
        serials = state['serials']
        names = state['names']
        if len(serials) != 1 or len(names) != 1:
            fail(errors, f'{prefix}: unstable identity names={names}, serials={serials}')
        accepted_frames = 0
        for stamp, record in state['records'].items():
            if 'metadata' not in record:
                continue
            trigger = record['metadata'][3]
            if trigger < common_first or trigger > common_last:
                continue
            accepted_frames += 1
            if set(record) != {'image', 'info', 'metadata'}:
                fail(errors, f'{prefix}: incomplete header group at {stamp}: {sorted(record)}')
                continue
            width, height, encoding = record['image']
            if record['metadata'][:3] != (width, height, encoding):
                fail(errors, f'{prefix}: image/metadata format mismatch at {stamp}')
            if record['info'] != (width, height):
                fail(errors, f'{prefix}: CameraInfo dimensions mismatch at {stamp}')
        if accepted_frames < args.min_frames:
            fail(errors, f'{prefix}: common-window frames {accepted_frames} below '
                 f'min_frames={args.min_frames}')
        width, height, encoding = state['first_format'] or (0, 0, '')
        accepted_stamps = [
            stamp for stamp, record in state['records'].items()
            if ('metadata' in record and
                common_first <= record['metadata'][3] <= common_last)
        ]
        if len(accepted_stamps) > 1:
            effective_hz = (len(accepted_stamps) - 1) * 1e9 / (
                max(accepted_stamps) - min(accepted_stamps))
        else:
            effective_hz = 0.0
        if (args.expected_rate > 0 and
                effective_hz < args.expected_rate * (1.0 - args.rate_tolerance)):
            fail(errors, f'{prefix}: effective rate {effective_hz:.3f} Hz below '
                 f'{args.expected_rate:.3f} Hz with tolerance {args.rate_tolerance:.3f}')
        summary['cameras'][prefix] = {
            'frames': accepted_frames,
            'raw_topic_counts': {
                'image': counts[0], 'camera_info': counts[1], 'metadata': counts[2]},
            'camera_name': next(iter(names), ''),
            'camera_serial': next(iter(serials), ''),
            'width': width,
            'height': height,
            'encoding': encoding,
            'effective_hz': effective_hz,
        }

    expected_members = set(prefixes)
    evaluated = {
        key: members for key, members in trigger_members.items()
        if common_first <= key <= common_last
    }
    expected_keys = set(range(common_first, common_last + 1))
    incomplete = [
        key for key in expected_keys if trigger_members.get(key, set()) != expected_members]
    incomplete_rate = len(incomplete) / len(expected_keys) if expected_keys else 1.0
    if not evaluated:
        fail(errors, 'no non-zero trigger_index values; cross-camera bursts cannot be verified')
    elif incomplete_rate > args.max_incomplete_burst_rate:
        fail(errors, f'incomplete burst rate {incomplete_rate:.6f} exceeds '
             f'{args.max_incomplete_burst_rate:.6f}')
    spreads_us = [
        (max(values) - min(values)) / 1000.0 for key, values in device_times.items()
        if key in evaluated and trigger_members[key] == expected_members
    ]
    summary['bursts'] = {
        'common_first_trigger_index': common_first,
        'common_last_trigger_index': common_last,
        'evaluated': len(evaluated),
        'complete': len(expected_keys) - len(incomplete),
        'incomplete': len(incomplete),
        'incomplete_rate': incomplete_rate,
        'max_device_timestamp_spread_us': max(spreads_us, default=0.0),
    }
    summary['result'] = 'FAIL' if errors else 'PASS'
    summary['errors'] = errors[:100]
    report = episode / 'validation_report.json'
    report.write_text(json.dumps(summary, indent=2, sort_keys=True) + '\n', encoding='utf-8')
    print(json.dumps(summary, indent=2, sort_keys=True))
    if errors:
        sys.exit(1)


if __name__ == '__main__':
    main()
