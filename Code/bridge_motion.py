# Python code written by Kevin & Ruairi

"""Serve the BRUTUS GIGA Motion viewer and relay its UDP packets."""
import argparse
import csv
import json
import secrets
import socket
import threading
import time
import webbrowser
from contextlib import ExitStack
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import NamedTuple

from wifi_check import UDP_PORT, UINT32_MAX, decode_packet, valid_integer

# The browser opens the simulator on the laptop. The GIGA sends its data over UDP.
HTTP_PORT = 8020
URL = f'http://127.0.0.1:{HTTP_PORT}'
ROOT = Path(__file__).resolve().parent
ASSETS = {
    '/': 'brutus_motion.html',
    '/index.html': 'brutus_motion.html',
    '/vendor/three.min.js': 'vendor/three.min.js',
    '/vendor/OrbitControls.js': 'vendor/OrbitControls.js',
    '/motion_trials.js': 'motion_trials.js',
}
PACKET_COLUMNS = ('boot', 'seq', 'stage', 'valid', 'fault', 'ready', 'relaxed')


class Frame(NamedTuple):
    sender: tuple
    received_ns: int
    packet: dict
    wire: bytes


class MotionBridge:
    def __init__(self, udp, log):
        self.udp = udp
        self.log = log
        # Keep the most recent packet so the browser can show the latest readings and arm pose.
        self.latest = None
        self.changed = threading.Condition()
        self.control = threading.Lock()
        self.done = threading.Event()

    # Listen for packets in the background while the web server runs.
    def listen(self):
        while not self.done.is_set():
            try:
                data, sender = self.udp.recvfrom(2048)
            except socket.timeout:
                continue
            except OSError as error:
                if not self.done.is_set():
                    print(f'UDP receive error: {error}', flush=True)
                return
            self.receive(data, sender, time.monotonic_ns())

    def receive(self, data, sender, received_ns):
        # Each GIGA packet should contain one line of JSON so it can be sent to the browser as one event.
        wire = data.strip()
        if sender[1] != UDP_PORT + 1 or b'\r' in wire or b'\n' in wire:
            return
        packet = decode_packet(wire)
        if not packet or 'motion' not in packet or not valid_integer(packet.get('calRequest'), 0, UINT32_MAX):
            return
        with self.changed:
            previous = self.latest
            if previous:
                # Keep using the current sender while it is still sending packets.
                if sender != previous.sender and received_ns - previous.received_ns < 2_000_000_000:
                    return
                if sender == previous.sender and packet['boot'] == previous.packet['boot']:
                    # Check the packet order and allow the sequence number to roll back to zero.
                    advance = (packet['seq'] - previous.packet['seq']) & UINT32_MAX
                    if not 0 < advance < 0x80000000:
                        return
            self.latest = Frame(sender, received_ns, packet, wire)
            # Wake up the browser stream and any control request waiting for a reply.
            self.changed.notify_all()
        # Save the readings, movement command and pause reason if recording is enabled.
        if self.log:
            writer, stream = self.log
            motion = packet['motion']
            try:
                writer.writerow([received_ns, sender[0], *(packet[key] for key in PACKET_COLUMNS),
                                 motion['command'], motion['pause'], *packet['raw'], *packet['level']])
                stream.flush()
            except OSError as error:
                print(f'Packet recording stopped: {error}', flush=True)
                self.log = None

    def request(self, stopped=None):
        # Send one control request at a time and use a recent packet to find the GIGA.
        with self.control, self.changed:
            latest = self.latest
            if not latest or time.monotonic_ns() - latest.received_ns > 1_000_000_000:
                return 409, 'Waiting for fresh GIGA motion data.'
            packet = latest.packet
            motion = packet['motion']
            if stopped is None and (packet['stage'] < 10 or motion['stopped']):
                return 409, 'Wait for calibration to finish and release STOP before calibrating.'
            # Use a new request ID so we can tell when the GIGA has replied to this command.
            previous = packet['calRequest'] if stopped is None else motion['stopRequest']
            request_id = secrets.randbelow(UINT32_MAX) + 1
            while request_id == previous:
                request_id = secrets.randbelow(UINT32_MAX) + 1
            # Include the boot ID so the command is for the GIGA session that sent the packet.
            boot = packet['boot']
            command = f'CAL {boot} {request_id}' if stopped is None else f'STOP {boot} {request_id} {int(stopped)}'

            def confirmed():
                current = self.latest
                if current.sender != latest.sender or current.packet['boot'] != boot:
                    return False
                state = current.packet
                if stopped is None:
                    return state['calRequest'] == request_id and state['stage'] < 10
                return state['motion']['stopRequest'] == request_id and state['motion']['stopped'] == int(stopped)

            # Give the GIGA 0.4 seconds to reply and try up to three times.
            for _ in range(3):
                self.udp.sendto(command.encode('ascii'), latest.sender)
                if self.changed.wait_for(confirmed, timeout=0.4):
                    if stopped is None:
                        return 200, 'GIGA confirmed calibration.'
                    return 200, 'GIGA confirmed STOP.' if stopped else 'GIGA released STOP. Relax to re-arm.'
            return 504, 'The GIGA did not confirm the request.'


class Viewer(BaseHTTPRequestHandler):
    def reply(self, status, body, content_type='application/json'):
        self.send_response(status)
        self.send_header('Content-Type', content_type)
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        self.wfile.write(body)

    def result(self, status, message):
        self.reply(status, json.dumps({'message': message}).encode())

    def do_GET(self):
        bridge = self.server.bridge
        # Load the simulator and its scripts from the project folder.
        if self.path in ASSETS:
            path = ROOT / ASSETS[self.path]
            try:
                body = path.read_bytes()
            except FileNotFoundError:
                return self.result(404, 'Viewer asset missing.')
            mime = 'text/html; charset=utf-8' if path.suffix == '.html' else 'text/javascript; charset=utf-8'
            self.reply(200, body, mime)
        elif self.path == '/status':
            self.reply(200, json.dumps({'recording': bridge.log is not None}).encode())
        elif self.path == '/events':
            self.stream_events(bridge)
        else:
            self.result(404, 'Unknown route.')

    def stream_events(self, bridge):
        self.send_response(200)
        # Keep this connection open so the browser gets new readings as they arrive.
        self.send_header('Content-Type', 'text/event-stream')
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        seen = None
        try:
            self.wfile.write(b': connected\n\n')
            while not bridge.done.is_set():
                with bridge.changed:
                    updated = bridge.changed.wait_for(
                        lambda: bridge.latest is not seen or bridge.done.is_set(), timeout=10)
                    if bridge.done.is_set():
                        break
                    seen = bridge.latest
                # Send packets less than 250 ms old. Otherwise, keep the connection open without sending old data.
                fresh = updated and seen and time.monotonic_ns() - seen.received_ns < 250_000_000
                self.wfile.write(b'data: ' + seen.wire + b'\n\n' if fresh else b': keepalive\n\n')
        except OSError:
            pass  # Browser closed the tab or disconnected.

    def do_POST(self):
        # Check the control header and the browser address before passing requests to the GIGA.
        if self.headers.get('X-Brutus-Control') != '1' or self.headers.get('Origin') not in (
                None, URL, f'http://localhost:{HTTP_PORT}'):
            return self.result(403, 'Open the BRUTUS viewer on localhost.')
        if self.path not in ('/calibrate', '/stop'):
            return self.result(404, 'Unknown route.')
        try:
            length = int(self.headers.get('Content-Length', '0'))
            if not 0 < length <= 512:
                raise ValueError()
            body = json.loads(self.rfile.read(length))
            if not isinstance(body, dict):
                raise ValueError()
            stopped = body.get('stopped')
            if self.path == '/stop' and type(stopped) is not bool:
                raise ValueError()
        except (ValueError, RecursionError):
            return self.result(400, 'Invalid control request.')
        try:
            self.result(*self.server.bridge.request(stopped if self.path == '/stop' else None))
        except OSError as error:
            self.result(503, f'Could not send to the GIGA: {error}')

    def log_message(self, *_args):
        pass


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--open', action='store_true', help='Open the simulator in your browser.')
    parser.add_argument('--record', action='store_true', help='Save received packets to a timestamped CSV.')
    args = parser.parse_args()
    with ExitStack() as files:
        udp = files.enter_context(socket.socket(socket.AF_INET, socket.SOCK_DGRAM))
        # On Windows, reserve the UDP port for this bridge.
        if hasattr(socket, 'SO_EXCLUSIVEADDRUSE'):
            udp.setsockopt(socket.SOL_SOCKET, socket.SO_EXCLUSIVEADDRUSE, 1)
        try:
            udp.bind(('', UDP_PORT))
            udp.settimeout(0.25)
            server = files.enter_context(ThreadingHTTPServer(('127.0.0.1', HTTP_PORT), Viewer))
        except OSError as error:
            parser.exit(1, f'Close the other BRUTUS bridge or Wi-Fi checker first. {error}\n')
        log = None
        # Make a new CSV for this run so the older recordings are kept.
        if args.record:
            folder = ROOT / 'motion-recordings'
            folder.mkdir(exist_ok=True)
            path = folder / (datetime.now().strftime('%Y%m%d-%H%M%S-%f') + '-packets.csv')
            stream = files.enter_context(path.open('x', encoding='utf-8', newline=''))
            writer = csv.writer(stream)
            writer.writerow(['receive_ns', 'source', *PACKET_COLUMNS, 'giga_motion_command', 'giga_pause_reason',
                             *(f'{key}{i}' for key in ('raw', 'level') for i in range(4))])
            stream.flush()
            log = writer, stream
            print(f'Recording {path}', flush=True)
        bridge = server.bridge = MotionBridge(udp, log)
        receiver = threading.Thread(target=bridge.listen, daemon=True)
        receiver.start()
        print(f'BRUTUS Motion | UDP {UDP_PORT} | {URL}/', flush=True)
        if args.open:
            webbrowser.open(URL + '/')
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass
        finally:
            # Let the receiver and browser streams stop before closing the connections.
            bridge.done.set()
            with bridge.changed:
                bridge.changed.notify_all()
            receiver.join()


if __name__ == '__main__':
    main()

