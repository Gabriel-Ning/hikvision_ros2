#!/usr/bin/env python3
"""Record a reproducible Hik camera episode as rosbag2 MCAP."""

import argparse
import datetime
import hashlib
import json
import pathlib
import shutil
import signal
import subprocess
import sys
import time


def run(command, check=True):
    return subprocess.run(command, check=check, text=True, capture_output=True)


def discover_topics():
    result = run(['ros2', 'topic', 'list', '-t'])
    topics = {}
    for line in result.stdout.splitlines():
        if ' [' not in line:
            continue
        name, type_part = line.split(' [', 1)
        topics[name] = type_part.rstrip(']')
    return topics


def camera_topic_groups(topics):
    groups = {}
    suffix_types = {
        '/image_raw': 'sensor_msgs/msg/Image',
        '/camera_info': 'sensor_msgs/msg/CameraInfo',
        '/metadata': 'hik_camera_msg/msg/FrameMetadata',
    }
    for topic, msg_type in topics.items():
        if not topic.startswith('/cameras/'):
            continue
        for suffix, expected_type in suffix_types.items():
            if topic.endswith(suffix):
                prefix = topic[:-len(suffix)]
                groups.setdefault(prefix, {})[suffix] = (topic, msg_type, expected_type)
    return groups


def sha256(path):
    digest = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(8 * 1024 * 1024), b''):
            digest.update(block)
    return digest.hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', required=True, help='New episode directory')
    parser.add_argument('--config', required=True, help='Camera parameter YAML used for this run')
    parser.add_argument('--camera-count', required=True, type=int)
    parser.add_argument(
        '--duration', type=float, default=30.0,
        help='Seconds; 0 records until Ctrl-C')
    parser.add_argument('--node', default='/hik_camera_node')
    parser.add_argument('--discovery-timeout', type=float, default=15.0,
                        help='Seconds to wait for all camera topics')
    parser.add_argument('--cache-size', type=int, default=1073741824,
                        help='rosbag2 cache bytes (default 1 GiB)')
    args = parser.parse_args()

    output = pathlib.Path(args.output).resolve()
    config = pathlib.Path(args.config).resolve()
    if output.exists():
        sys.exit(f'output already exists: {output}')
    if not config.is_file():
        sys.exit(f'config does not exist: {config}')

    deadline = time.monotonic() + args.discovery_timeout
    while True:
        topics = discover_topics()
        groups = camera_topic_groups(topics)
        complete_count = sum(len(entries) == 3 for entries in groups.values())
        if complete_count == args.camera_count or time.monotonic() >= deadline:
            break
        time.sleep(0.5)
    complete = {}
    errors = []
    for prefix, entries in sorted(groups.items()):
        if len(entries) != 3:
            errors.append(f'{prefix}: incomplete camera topics: {sorted(entries)}')
            continue
        for suffix, (_, actual, expected) in entries.items():
            if actual != expected:
                errors.append(f'{prefix}{suffix}: expected {expected}, got {actual}')
        complete[prefix] = entries
    if len(complete) != args.camera_count:
        errors.append(f'expected {args.camera_count} complete cameras, discovered {len(complete)}')
    if errors:
        sys.exit('refusing to record:\n  ' + '\n  '.join(errors))

    record_topics = []
    for entries in complete.values():
        record_topics.extend(entries[suffix][0] for suffix in
                             ('/image_raw', '/camera_info', '/metadata'))
    node_parts = args.node.rstrip('/').split('/')
    namespace = '/'.join(node_parts[:-1]) or '/'
    namespace = namespace.rstrip('/')
    for topic in (f'{namespace}/statistics', f'{namespace}/burst'):
        if topic in topics:
            record_topics.append(topic)

    output.mkdir(parents=True)
    bag_dir = output / 'bag'
    shutil.copy2(config, output / 'camera_config.yaml')
    params = run(['ros2', 'param', 'dump', args.node])
    (output / 'runtime_parameters.yaml').write_text(params.stdout, encoding='utf-8')

    command = [
        'ros2', 'bag', 'record', '--storage', 'mcap', '--output', str(bag_dir),
        '--storage-preset-profile', 'fastwrite', '--max-cache-size', str(args.cache_size),
        '--disable-keyboard-controls', '--topics', *sorted(record_topics),
    ]
    revision = run(['git', 'rev-parse', 'HEAD'], check=False).stdout.strip()
    manifest = {
        'schema_version': 1,
        'created_utc': datetime.datetime.now(datetime.timezone.utc).isoformat(),
        'camera_count': args.camera_count,
        'camera_prefixes': sorted(complete),
        'topics': {name: topics[name] for name in sorted(record_topics)},
        'camera_config': 'camera_config.yaml',
        'runtime_parameters': 'runtime_parameters.yaml',
        'storage_id': 'mcap',
        'storage_preset': 'fastwrite',
        'git_revision': revision or 'unknown',
        'record_command': command,
    }
    (output / 'manifest.json').write_text(
        json.dumps(manifest, indent=2, sort_keys=True) + '\n', encoding='utf-8')

    process = subprocess.Popen(command)
    try:
        if args.duration > 0:
            deadline = time.monotonic() + args.duration
            while process.poll() is None and time.monotonic() < deadline:
                time.sleep(0.2)
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
        return_code = process.wait()
    except KeyboardInterrupt:
        process.send_signal(signal.SIGINT)
        return_code = process.wait()
    if return_code != 0:
        sys.exit(f'rosbag2 recorder exited with {return_code}')
    bag_files = sorted(path for path in bag_dir.rglob('*') if path.is_file())
    manifest['completed_utc'] = datetime.datetime.now(
        datetime.timezone.utc).isoformat()
    manifest['bag_files'] = {
        str(path.relative_to(output)): path.stat().st_size for path in bag_files}
    (output / 'manifest.json').write_text(
        json.dumps(manifest, indent=2, sort_keys=True) + '\n', encoding='utf-8')
    checksum_files = bag_files + [
        output / 'camera_config.yaml', output / 'runtime_parameters.yaml',
        output / 'manifest.json']
    checksum_text = ''.join(
        f'{sha256(path)}  {path.relative_to(output)}\n' for path in checksum_files)
    (output / 'checksums.sha256').write_text(checksum_text, encoding='utf-8')
    print(f'episode recorded: {output}')


if __name__ == '__main__':
    main()
