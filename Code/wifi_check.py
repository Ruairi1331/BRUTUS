# Python code written by Kevin & Ruairi

"""Receive BRUTUS v1 UDP packets on the laptop and check link continuity."""
import argparse
import csv
from datetime import datetime, timezone
import ipaddress
import json
import socket
from time import monotonic

# The bridge and this checker use the same UDP port, so run one at a time.
UDP_PORT = 5025
UINT32_MAX = 0xFFFFFFFF
MOTION_COMMANDS = ('hold', 'home', 'shoulder_rotation', 'shoulder_lift', 'elbow', 'hand_grip',
                   'raised_right_to_left', 'raised_left_to_right')
MOTION_REASONS = ('', 'calibration_in_progress', 'release_to_arm', 'input_rail_fault',
                  'no_calibrated_channels', 'no_clear_command', 'shoulder_needs_reset',
                  'stop_latched', 'at_rest', 'target_reached', 'joint_limit')
# The GIGA sends joint angles in hundredths of a degree, so 9000 means 90 degrees.
JOINT_LIMITS = ((-1000, 9000), (-6000, 9000), (0, 13500), (0, 9000), (-9000, 5500))
FIELD_RANGES = {
    'v': (1, 1), 'boot': (1, UINT32_MAX), 'seq': (0, UINT32_MAX),
    'stage': (0, 10), 'valid': (0, 15), 'fault': (0, 15),
    'ready': (0, 1), 'relaxed': (0, 1), 'elbow': (-1, 1), 'grip': (-1, 1),
}
CSV_HEADER = ['utc', 'receive_s', 'source'] + list(FIELD_RANGES) + [
    'raw0', 'raw1', 'raw2', 'raw3', 'level0', 'level1', 'level2', 'level3', 'sequence_status',
]


def valid_integer(value, low, high):
    return type(value) is int and low <= value <= high


def decode_packet(data):
    # The bridge uses this check too, so both programs reject the same malformed packets.
    try:
        packet = json.loads(data.decode('utf-8').strip())
    except (UnicodeDecodeError, ValueError, RecursionError):
        return None
    if not isinstance(packet, dict):
        return None
    for key, (low, high) in FIELD_RANGES.items():
        if not valid_integer(packet.get(key), low, high):
            return None
    # Check all four channels. Raw readings are 12-bit, and 1000 means 100% activation.
    for key, limit in {'raw': 4095, 'level': 1000}.items():
        values = packet.get(key)
        if not isinstance(values, list) or len(values) != 4:
            return None
        if not all(valid_integer(value, 0, limit) for value in values):
            return None
    # A ready packet must show a finished calibration and no faults on the calibrated channels.
    if packet['ready']:
        if packet['stage'] != 10 or not packet['valid'] or packet['fault'] & packet['valid']:
            return None
    elif packet['elbow'] or packet['grip']:
        return None
    # Older sketches can send readings on their own. Check commands and angles when motion data is present.
    if 'motion' in packet:
        motion = packet['motion']
        if (not isinstance(motion, dict) or motion.get('command') not in MOTION_COMMANDS
                or motion.get('pause') not in MOTION_REASONS
                or not valid_integer(motion.get('stopped'), 0, 1)
                or not valid_integer(motion.get('stopRequest'), 0, UINT32_MAX)
                or (motion['stopped'] and packet['ready'])
                or (not packet['ready'] and motion['command'] != 'hold')):
            return None
        for field in ('angles', 'targets'):
            values = motion.get(field)
            if (not isinstance(values, list) or len(values) != len(JOINT_LIMITS)
                    or not all(valid_integer(value, *limits) for value, limits in zip(values, JOINT_LIMITS))):
                return None
    return packet


def watch(receiver, duration, source, writer):
    counts = dict(valid=0, invalid=0, ignored=0, missing=0, duplicate=0, late=0, restarts=0)
    # Use a steady clock for the test so changes to the computer's time do not affect the gaps.
    started = monotonic()
    deadline = started + duration
    boot = sequence = None
    retired_boots = set()
    first_fresh_at = last_fresh_at = None
    fresh_packets = 0
    max_gap = 0.0
    while (remaining := deadline - monotonic()) > 0:
        # Only wait for as long as is left in the test.
        receiver.settimeout(remaining)
        try:
            data, (sender, _) = receiver.recvfrom(65535)
        except socket.timeout:
            break
        now = monotonic()
        if source is not None and sender != source:
            counts['ignored'] += 1
            continue
        if data.startswith(b'BRC1'):
            continue  # The trial firmware sends sample batches separately from state.
        packet = decode_packet(data)
        if packet is None:
            counts['invalid'] += 1
            continue
        # If no IP was given, use the sender of the first valid packet for the rest of the test.
        if source is None:
            source = sender
        counts['valid'] += 1
        current_boot, current_seq = packet['boot'], packet['seq']
        status = 'first' if boot is None else 'ok'
        # The boot ID changes after a restart. Count any packets from a previous boot as late.
        if current_boot in retired_boots:
            status = 'late'
        elif boot is not None and current_boot != boot:
            retired_boots.add(boot)
            status = 'restart'
            counts['restarts'] += 1
        elif boot is not None:
            # Compare sequence numbers even when the counter wraps back to zero.
            advance = (current_seq - sequence) & UINT32_MAX
            if advance == 0:
                status = 'duplicate'
            elif advance >= 0x80000000:
                status = 'late'
            elif advance > 1:
                status = 'gap'
                # A jump of three means two packets were skipped in the sequence.
                counts['missing'] += advance - 1
        if status in ('duplicate', 'late'):
            counts[status] += 1
        else:
            # Use new packets in order when calculating the longest gap.
            if first_fresh_at is None:
                first_fresh_at = now
            if last_fresh_at is not None:
                max_gap = max(max_gap, now - last_fresh_at)
            last_fresh_at = now
            fresh_packets += 1
            boot, sequence = current_boot, current_seq
        if writer is not None:
            writer.writerow([
                datetime.now(timezone.utc).isoformat(timespec='milliseconds'),
                f'{now - started:.6f}', source, *(packet[key] for key in FIELD_RANGES),
                *packet['raw'], *packet['level'], status,
            ])
    rate = 0.0
    # Divide the number of intervals by the time between the first and last fresh packets.
    if fresh_packets > 1 and last_fresh_at > first_fresh_at:
        rate = (fresh_packets - 1) / (last_fresh_at - first_fresh_at)
    print(f'Sender: {source or "none"} | Fresh packets: {fresh_packets} | Observed rate: {rate:.1f} Hz')
    print(f'Maximum gap between fresh packets: {max_gap * 1000:.1f} ms')
    if last_fresh_at is not None:
        print(f'First fresh packet after {first_fresh_at - started:.3f} s')
        print(f'Trailing silence: {max(0, deadline - last_fresh_at):.3f} s')
    for name, count in counts.items():
        print(f'{name}: {count}')
    return 0 if fresh_packets else 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seconds', type=int, default=60)
    parser.add_argument('--source', type=ipaddress.IPv4Address, help='GIGA IPv4. Defaults to the first valid sender.')
    parser.add_argument('--csv', help='Write accepted and late/duplicate packet rows to a new file.')
    args = parser.parse_args()
    if args.seconds < 1:
        parser.error('--seconds must be at least 1')
    source = str(args.source) if args.source else None
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as receiver:
            if hasattr(socket, 'SO_EXCLUSIVEADDRUSE'):
                receiver.setsockopt(socket.SOL_SOCKET, socket.SO_EXCLUSIVEADDRUSE, 1)
            receiver.bind(('', UDP_PORT))
            print(f'Listening on UDP {UDP_PORT} for {args.seconds} seconds.', flush=True)
            if args.csv is None:
                return watch(receiver, args.seconds, source, None)
            # Create a new CSV so we keep any results from an earlier test.
            with open(args.csv, 'x', newline='', encoding='utf-8') as log:
                writer = csv.writer(log)
                writer.writerow(CSV_HEADER)
                return watch(receiver, args.seconds, source, writer)
    except FileExistsError:
        parser.exit(2, 'Choose a new CSV filename. The existing file was kept.\n')
    except OSError as error:
        parser.exit(2, f'{error}. Check that UDP {UDP_PORT} is available and the CSV path is writable.\n')


if __name__ == '__main__':
    raise SystemExit(main())
