#!/usr/bin/env python3
"""Run an online production acceptance test for a synchronized Hik camera node."""

import argparse
import collections
import json
import pathlib
import sys
import time

from hik_camera_msg.msg import BurstStatistics, CameraStatistics, FrameMetadata
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
import yaml


CAMERA_TYPES = {
    '/image_raw': 'sensor_msgs/msg/Image',
    '/camera_info': 'sensor_msgs/msg/CameraInfo',
    '/metadata': 'hik_camera_msg/msg/FrameMetadata',
}


def stamp_ns(message):
    return message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec


def discover_camera_topics(node):
    topics = dict(node.get_topic_names_and_types())
    groups = {}
    for topic, types in topics.items():
        if not topic.startswith('/cameras/'):
            continue
        for suffix, expected_type in CAMERA_TYPES.items():
            if topic.endswith(suffix):
                prefix = topic[:-len(suffix)]
                groups.setdefault(prefix, {})[suffix] = (topic, types, expected_type)
    return groups


def load_camera_config(path):
    """Load the acquisition contract from a ROS parameter YAML file."""
    document = yaml.safe_load(path.read_text(encoding='utf-8'))
    if not isinstance(document, dict):
        raise ValueError('config root must be a mapping')
    parameter_blocks = [
        value['ros__parameters'] for value in document.values()
        if isinstance(value, dict) and isinstance(value.get('ros__parameters'), dict)
    ]
    if len(parameter_blocks) != 1:
        raise ValueError('config must contain exactly one ros__parameters block')
    parameters = parameter_blocks[0]
    names = parameters.get('camera_names', [])
    serials = parameters.get('camera_serials', [])
    if not names or len(names) != len(serials):
        raise ValueError('camera_names and camera_serials must be non-empty and equal length')
    return {
        'camera_count': len(names),
        'expected_identities': dict(zip(names, serials)),
        'expected_rate': float(parameters['frame_rate']),
        'width': int(parameters['width']),
        'height': int(parameters['height']),
        'encoding': parameters.get('image_encoding', 'bayer_rggb8'),
    }


class AcceptanceMonitor:
    """Collect only the metadata needed to validate the live publish contract."""

    def __init__(self, args, prefixes):
        self.args = args
        self.prefixes = prefixes
        self.reset_measurement()
        self.statistics_samples = 0
        self.max_queue_depth = 0
        self.max_queue_high_watermark = 0
        self.max_dropped_incomplete = 0
        self.max_dropped_complete = 0
        self.max_late_frames = 0
        self.max_duplicate_frames = 0
        self.max_bursts_miss = 0
        self.max_action_fail = 0
        self.bad_ptp_topology_samples = 0
        self.last_action_fps = 0.0
        self.last_effective_fps = 0.0
        self.burst_events = 0
        self.bad_burst_events = 0

    def reset_measurement(self):
        self.states = {
            prefix: {
                'images': {}, 'infos': {}, 'metadata': {},
                'last_image_stamp': None, 'last_info_stamp': None,
                'last_metadata_stamp': None, 'last_capture': None,
                'last_trigger': None, 'last_frame': None, 'last_device': None,
                'frame_trigger_offset': None,
                'serials': set(), 'names': set(),
                'errors': collections.Counter(),
            }
            for prefix in self.prefixes
        }

    @staticmethod
    def mark_error(state, name):
        state['errors'][name] += 1

    def on_image(self, prefix, message):
        state = self.states[prefix]
        stamp = stamp_ns(message)
        if state['last_image_stamp'] is not None and stamp <= state['last_image_stamp']:
            self.mark_error(state, 'non_monotonic_image_stamp')
        state['last_image_stamp'] = stamp
        payload_ok = len(message.data) == message.step * message.height
        format_ok = (
            message.width == self.args.width and
            message.height == self.args.height and
            message.encoding == self.args.encoding and
            message.step == self.args.width)
        if not payload_ok:
            self.mark_error(state, 'invalid_image_payload_size')
        if not format_ok:
            self.mark_error(state, 'invalid_image_format')
        state['images'][stamp] = True

    def on_info(self, prefix, message):
        state = self.states[prefix]
        stamp = stamp_ns(message)
        if state['last_info_stamp'] is not None and stamp <= state['last_info_stamp']:
            self.mark_error(state, 'non_monotonic_camera_info_stamp')
        state['last_info_stamp'] = stamp
        if message.width != self.args.width or message.height != self.args.height:
            self.mark_error(state, 'invalid_camera_info_dimensions')
        state['infos'][stamp] = True

    def on_metadata(self, prefix, message):
        state = self.states[prefix]
        stamp = stamp_ns(message)
        if state['last_metadata_stamp'] is not None and stamp <= state['last_metadata_stamp']:
            self.mark_error(state, 'non_monotonic_metadata_stamp')
        if (state['last_capture'] is not None and
                message.capture_sequence != state['last_capture'] + 1):
            self.mark_error(state, 'non_consecutive_capture_sequence')
        if (state['last_trigger'] is not None and
                message.trigger_index != state['last_trigger'] + 1):
            self.mark_error(state, 'non_consecutive_trigger_index')
        if (state['last_frame'] is not None and
                message.frame_number != state['last_frame'] + 1):
            self.mark_error(state, 'non_consecutive_frame_number')
        frame_trigger_offset = int(message.frame_number) - int(message.trigger_index)
        if state['frame_trigger_offset'] is None:
            state['frame_trigger_offset'] = frame_trigger_offset
        elif frame_trigger_offset != state['frame_trigger_offset']:
            self.mark_error(state, 'unstable_frame_trigger_offset')
        if (state['last_device'] is not None and
                message.device_timestamp_ns <= state['last_device']):
            self.mark_error(state, 'non_monotonic_device_timestamp')
        if message.trigger_index == 0:
            self.mark_error(state, 'zero_trigger_index')
        if message.lost_packet_count != 0:
            self.mark_error(state, 'lost_packets')
        if not message.device_timestamp_ptp_locked:
            self.mark_error(state, 'ptp_not_locked')
        if (message.width != self.args.width or message.height != self.args.height or
                message.encoding != self.args.encoding):
            self.mark_error(state, 'invalid_metadata_format')
        state['last_metadata_stamp'] = stamp
        state['last_capture'] = message.capture_sequence
        state['last_trigger'] = message.trigger_index
        state['last_frame'] = message.frame_number
        state['last_device'] = message.device_timestamp_ns
        state['serials'].add(message.camera_serial)
        state['names'].add(message.camera_name)
        state['metadata'][message.trigger_index] = (stamp, message.device_timestamp_ns)

    def on_statistics(self, message):
        sync = message.sync
        self.statistics_samples += 1
        self.max_queue_depth = max(self.max_queue_depth, sync.publish_queue_depth)
        self.max_queue_high_watermark = max(
            self.max_queue_high_watermark, sync.publish_queue_high_watermark)
        self.max_dropped_incomplete = max(
            self.max_dropped_incomplete, sync.publish_bursts_dropped_incomplete)
        self.max_dropped_complete = max(
            self.max_dropped_complete, sync.publish_bursts_dropped_complete)
        self.max_late_frames = max(self.max_late_frames, sync.publish_late_frames)
        self.max_duplicate_frames = max(
            self.max_duplicate_frames, sync.publish_duplicate_frames)
        self.max_bursts_miss = max(self.max_bursts_miss, sync.bursts_miss)
        self.max_action_fail = max(self.max_action_fail, sync.action_fail)
        if sync.ptp_master_count != 1 or sync.ptp_slave_count != self.args.camera_count - 1:
            self.bad_ptp_topology_samples += 1
        self.last_action_fps = sync.action_fps
        self.last_effective_fps = sync.effective_fps

    def on_burst(self, message):
        self.burst_events += 1
        if not message.all_cameras_got or not message.action_ok:
            self.bad_burst_events += 1

    def report(self):
        errors = []
        cameras = {}
        trigger_sets = []
        for state in self.states.values():
            complete_triggers = {
                trigger for trigger, (stamp, _) in state['metadata'].items()
                if stamp in state['images'] and stamp in state['infos']
            }
            trigger_sets.append(complete_triggers)
        if any(not values for values in trigger_sets):
            common_first, common_last = 1, 0
        else:
            common_first = max(min(values) for values in trigger_sets)
            common_last = min(max(values) for values in trigger_sets)
        expected_triggers = set(range(common_first, common_last + 1))
        device_times = collections.defaultdict(list)

        for prefix, state in self.states.items():
            accepted = {
                trigger: values for trigger, values in state['metadata'].items()
                if common_first <= trigger <= common_last
            }
            for trigger, (stamp, device_time) in accepted.items():
                device_times[trigger].append(device_time)
                if stamp not in state['images'] or stamp not in state['infos']:
                    state['errors']['incomplete_header_group'] += 1
            missing = expected_triggers - set(accepted)
            if missing:
                state['errors']['missing_triggers'] += len(missing)
            stamps = [stamp for stamp, _ in accepted.values()]
            effective_hz = 0.0
            if len(stamps) > 1 and max(stamps) > min(stamps):
                effective_hz = (len(stamps) - 1) * 1e9 / (max(stamps) - min(stamps))
            minimum_frames = self.args.min_frames
            if minimum_frames == 0:
                minimum_frames = int(
                    self.args.duration * self.args.expected_rate *
                    (1.0 - self.args.rate_tolerance)) - 2
            if len(accepted) < max(1, minimum_frames):
                state['errors']['insufficient_frames'] += 1
            if effective_hz < self.args.expected_rate * (1.0 - self.args.rate_tolerance):
                state['errors']['rate_below_threshold'] += 1
            if len(state['serials']) != 1 or len(state['names']) != 1:
                state['errors']['unstable_identity'] += 1
            expected_name = prefix.rsplit('/', 1)[-1]
            expected_serial = self.args.expected_identities.get(expected_name)
            if state['names'] != {expected_name} or state['serials'] != {expected_serial}:
                state['errors']['identity_does_not_match_config'] += 1
            if state['errors']:
                errors.append(f'{prefix}: {dict(state["errors"])}')
            cameras[prefix] = {
                'accepted_frames': len(accepted),
                'effective_hz': effective_hz,
                'camera_name': next(iter(state['names']), ''),
                'camera_serial': next(iter(state['serials']), ''),
                'frame_trigger_offset': state['frame_trigger_offset'],
                'errors': dict(state['errors']),
            }

        spreads_us = [
            (max(values) - min(values)) / 1000.0
            for values in device_times.values()
            if len(values) == self.args.camera_count
        ]
        max_spread_us = max(spreads_us, default=0.0)
        complete_bursts = sum(
            len(device_times[trigger]) == self.args.camera_count
            for trigger in expected_triggers)
        if not expected_triggers:
            errors.append('no common non-zero trigger interval')
        if complete_bursts != len(expected_triggers):
            errors.append('incomplete cross-camera bursts in common trigger interval')
        if max_spread_us > self.args.max_spread_us:
            errors.append(
                f'max device timestamp spread {max_spread_us:.3f} us exceeds '
                f'{self.args.max_spread_us:.3f} us')
        if self.statistics_samples == 0:
            errors.append('no CameraStatistics messages received')
        if self.burst_events == 0:
            errors.append('no BurstStatistics messages received')
        if self.bad_burst_events:
            errors.append(f'{self.bad_burst_events} failed burst events')
        if self.bad_ptp_topology_samples:
            errors.append(f'{self.bad_ptp_topology_samples} bad PTP topology samples')
        counters = {
            'dropped_incomplete': self.max_dropped_incomplete,
            'dropped_complete': self.max_dropped_complete,
            'late_frames': self.max_late_frames,
            'duplicate_frames': self.max_duplicate_frames,
            'bursts_miss': self.max_bursts_miss,
            'action_fail': self.max_action_fail,
        }
        nonzero_counters = {key: value for key, value in counters.items() if value != 0}
        if nonzero_counters:
            errors.append(f'non-zero driver error counters: {nonzero_counters}')
        if self.max_queue_high_watermark > self.args.max_queue_high_watermark:
            errors.append(
                f'publish queue high watermark {self.max_queue_high_watermark} exceeds '
                f'{self.args.max_queue_high_watermark}')
        minimum_rate = self.args.expected_rate * (1.0 - self.args.rate_tolerance)
        if self.last_action_fps < minimum_rate or self.last_effective_fps < minimum_rate:
            errors.append(
                f'driver rates below threshold: action={self.last_action_fps:.3f}, '
                f'effective={self.last_effective_fps:.3f}, minimum={minimum_rate:.3f}')

        return {
            'schema_version': 1,
            'result': 'FAIL' if errors else 'PASS',
            'errors': errors,
            'camera_count': len(self.prefixes),
            'duration_sec': self.args.duration,
            'expected_rate_hz': self.args.expected_rate,
            'cameras': cameras,
            'bursts': {
                'common_first_trigger_index': common_first,
                'common_last_trigger_index': common_last,
                'expected': len(expected_triggers),
                'complete': complete_bursts,
                'max_device_timestamp_spread_us': max_spread_us,
                'events': self.burst_events,
                'bad_events': self.bad_burst_events,
            },
            'driver': {
                'statistics_samples': self.statistics_samples,
                'last_action_fps': self.last_action_fps,
                'last_effective_fps': self.last_effective_fps,
                'max_queue_depth': self.max_queue_depth,
                'max_queue_high_watermark': self.max_queue_high_watermark,
                **counters,
            },
        }


def validate_arguments(args):
    if args.camera_count <= 0:
        return '--camera-count must be positive'
    if args.duration < 5.0:
        return '--duration must be at least 5 seconds'
    if args.expected_rate <= 0.0:
        return '--expected-rate must be positive'
    if not 0.0 <= args.rate_tolerance < 1.0:
        return '--rate-tolerance must be in [0, 1)'
    if args.width <= 0 or args.height <= 0:
        return '--width and --height must be positive'
    if args.max_spread_us <= 0.0:
        return '--max-spread-us must be positive'
    return ''


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', required=True, help='Camera parameter YAML under test')
    parser.add_argument('--duration', type=float, default=30.0)
    parser.add_argument('--discovery-timeout', type=float, default=15.0)
    parser.add_argument('--rate-tolerance', type=float, default=0.02)
    parser.add_argument('--min-frames', type=int, default=0)
    parser.add_argument('--max-spread-us', type=float, default=50.0)
    parser.add_argument('--max-queue-high-watermark', type=int, default=8)
    parser.add_argument('--statistics-topic', default='/statistics')
    parser.add_argument('--burst-topic', default='/burst')
    parser.add_argument('--report', default='hik_camera_acceptance.json')
    args = parser.parse_args()

    try:
        contract = load_camera_config(pathlib.Path(args.config).resolve())
    except (OSError, KeyError, TypeError, ValueError, yaml.YAMLError) as error:
        parser.error(f'invalid --config: {error}')
    for name, value in contract.items():
        setattr(args, name, value)

    argument_error = validate_arguments(args)
    if argument_error:
        parser.error(argument_error)

    rclpy.init()
    node = rclpy.create_node('hik_camera_acceptance')
    try:
        deadline = time.monotonic() + args.discovery_timeout
        groups = {}
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            groups = discover_camera_topics(node)
            complete = {
                prefix: entries for prefix, entries in groups.items()
                if set(entries) == set(CAMERA_TYPES)
            }
            if len(complete) == args.camera_count:
                break
        else:
            complete = {}

        discovery_errors = []
        if len(complete) != args.camera_count:
            discovery_errors.append(
                f'expected {args.camera_count} complete cameras, discovered {len(complete)}')
        incomplete = set(groups) - set(complete)
        if incomplete:
            discovery_errors.append(f'incomplete camera topic groups: {sorted(incomplete)}')
        for prefix, entries in complete.items():
            for suffix, (_, actual_types, expected_type) in entries.items():
                if actual_types != [expected_type]:
                    discovery_errors.append(
                        f'{prefix}{suffix}: expected [{expected_type}], got {actual_types}')
        if discovery_errors:
            report = {'schema_version': 1, 'result': 'FAIL', 'errors': discovery_errors}
            pathlib.Path(args.report).write_text(
                json.dumps(report, indent=2, sort_keys=True) + '\n', encoding='utf-8')
            print(json.dumps(report, indent=2, sort_keys=True))
            return 1

        prefixes = sorted(complete)
        monitor = AcceptanceMonitor(args, prefixes)
        subscriptions = []
        for prefix in prefixes:
            entries = complete[prefix]
            subscriptions.append(node.create_subscription(
                Image, entries['/image_raw'][0],
                lambda message, camera=prefix: monitor.on_image(camera, message),
                qos_profile_sensor_data))
            subscriptions.append(node.create_subscription(
                CameraInfo, entries['/camera_info'][0],
                lambda message, camera=prefix: monitor.on_info(camera, message),
                qos_profile_sensor_data))
            subscriptions.append(node.create_subscription(
                FrameMetadata, entries['/metadata'][0],
                lambda message, camera=prefix: monitor.on_metadata(camera, message),
                qos_profile_sensor_data))
        subscriptions.append(node.create_subscription(
            CameraStatistics, args.statistics_topic, monitor.on_statistics, 10))
        subscriptions.append(node.create_subscription(
            BurstStatistics, args.burst_topic, monitor.on_burst, 100))

        print(
            f'discovered {len(prefixes)} cameras; measuring synchronized publishing '
            f'for {args.duration:.1f} s')
        measurement_deadline = time.monotonic() + args.duration
        while rclpy.ok() and time.monotonic() < measurement_deadline:
            rclpy.spin_once(node, timeout_sec=0.1)

        report = monitor.report()
        pathlib.Path(args.report).write_text(
            json.dumps(report, indent=2, sort_keys=True) + '\n', encoding='utf-8')
        print(json.dumps(report, indent=2, sort_keys=True))
        return 0 if report['result'] == 'PASS' else 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
