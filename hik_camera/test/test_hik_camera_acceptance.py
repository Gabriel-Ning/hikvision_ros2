"""Unit tests for the online Hik camera acceptance contract."""

import importlib.util
import pathlib
import types


SCRIPT = pathlib.Path(__file__).parents[1] / 'scripts' / 'hik_camera_acceptance.py'
SPEC = importlib.util.spec_from_file_location('hik_camera_acceptance', SCRIPT)
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)


def arguments():
    """Return the production 8-camera acceptance defaults."""
    return types.SimpleNamespace(
        camera_count=2, duration=5.0, expected_rate=10.0,
        rate_tolerance=0.2, min_frames=3, width=2, height=2,
        encoding='bayer_rggb8', max_spread_us=50.0,
        max_queue_high_watermark=8,
        expected_identities={'a': 'serial-a', 'b': 'serial-b'})


def header(stamp):
    """Create a minimal ROS-like header."""
    return types.SimpleNamespace(
        stamp=types.SimpleNamespace(sec=0, nanosec=stamp))


def metadata(stamp, trigger, device_time, name, serial):
    """Create a valid metadata message for one camera."""
    return types.SimpleNamespace(
        header=header(stamp), capture_sequence=trigger,
        trigger_index=trigger, device_timestamp_ns=device_time,
        lost_packet_count=0, device_timestamp_ptp_locked=True,
        width=2, height=2, encoding='bayer_rggb8',
        camera_name=name, camera_serial=serial)


def test_complete_synchronized_stream_passes():
    """A complete, ordered two-camera stream satisfies the contract."""
    monitor = MODULE.AcceptanceMonitor(arguments(), ['/cameras/a', '/cameras/b'])
    for trigger in range(1, 6):
        stamp = trigger * 100_000_000
        for prefix, offset in (('/cameras/a', 0), ('/cameras/b', 10_000)):
            image = types.SimpleNamespace(
                header=header(stamp), data=bytes(4), step=2, height=2,
                width=2, encoding='bayer_rggb8')
            info = types.SimpleNamespace(header=header(stamp), width=2, height=2)
            monitor.on_image(prefix, image)
            monitor.on_info(prefix, info)
            monitor.on_metadata(
                prefix, metadata(stamp, trigger, trigger * 100_000_000 + offset,
                                 prefix.rsplit('/', 1)[-1], f'serial-{prefix[-1]}'))
    monitor.statistics_samples = 1
    monitor.burst_events = 5
    monitor.last_action_fps = 10.0
    monitor.last_effective_fps = 10.0

    report = monitor.report()

    assert report['result'] == 'PASS'
    assert report['bursts']['complete'] == 5


def test_driver_drop_counter_fails_acceptance():
    """A driver-reported queue drop is always an acceptance failure."""
    monitor = MODULE.AcceptanceMonitor(arguments(), ['/cameras/a', '/cameras/b'])
    monitor.max_dropped_incomplete = 1

    report = monitor.report()

    assert report['result'] == 'FAIL'
    assert any('non-zero driver error counters' in error for error in report['errors'])
