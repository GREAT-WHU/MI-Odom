#!/usr/bin/env python3
"""Run the upstream launch files with a dedicated ROS master and fresh output."""
import argparse
import datetime
import json
import math
import os
from pathlib import Path
import socket
import subprocess
import sys
import time

from inputs import ROOT as root, PKG as pkg, configuration, options, real_bag, validate

stamp = datetime.datetime.now().strftime('%Y%m%d-%H%M%S-%f')
parser = argparse.ArgumentParser(description='Generate data or launch a local ROS playback')
parser.add_argument('mode', choices=('generate', 'simu', 'real'))
parser.add_argument('--visualize', action='store_true', help='Show simulator windows')
parser.add_argument('--rate', type=float, default=1.0, help='Playback speed')
options(parser)
args = parser.parse_args()
validate(parser, args)
if args.mode == 'generate' and args.imus != 3:
    parser.error('Set the simulated sensor count in mimu-simu.launch')
if not math.isfinite(args.rate) or args.rate <= 0:
    parser.error('--rate must exceed 0')
if args.visualize and args.mode != 'generate':
    parser.error('--visualize requires generate')

def new_master():
    with socket.socket() as s:
        s.bind(('127.0.0.1', 0))
        port = s.getsockname()[1]
    os.environ['ROS_MASTER_URI'] = 'http://127.0.0.1:%d' % port
    return port

def prepare_simulation():
    folder = pkg / 'dataset'
    folder.mkdir(exist_ok=True)
    # Always generate into an unused folder. Keep older simulations reproducible.
    if any((folder / f).exists() for f in ('simu_imus.bag','truth_align_to_imu0.yaml','trajectory.json')):
        folder = folder / stamp
        folder.mkdir()
    log = root / 'logs' / ('generate-' + stamp + '.log')
    print('Generating simulation. Log:', log, flush=True)
    return folder, log

def check_simulation(folder, log):
    for filename in ('simu_imus.bag','truth_align_to_imu0.yaml','trajectory.json'):
        path = folder / filename
        if not path.is_file() or not path.stat().st_size:
            raise RuntimeError('Missing simulation files. See ' + str(log))
    import rosbag
    with rosbag.Bag(str(folder / 'simu_imus.bag')) as bag:
        topics = bag.get_type_and_topic_info().topics
        if not all('/imu%d/frame' % i in topics for i in range(3)):
            raise RuntimeError('Missing simulated IMU topics')
        print('Generated %d IMU streams with %d messages.' % (len(topics),bag.get_message_count()))
    (pkg / 'dataset/latest.txt').write_text(str(folder) + '\n')
    print('Dataset:', folder, flush=True)

if args.mode == 'generate':
    out, log = prepare_simulation()
    launch = pkg / 'launch/mimu-simu.launch'
    params = ['output_path:=' + str(out), 'visualize:=' + str(args.visualize).lower()]
    finish_process = 'mimu_simu_node-'
else:
    if args.mode == 'simu':
        marker = pkg / 'dataset/latest.txt'
        folder = Path(marker.read_text().strip()) if marker.is_file() else pkg / 'dataset'
        bag = folder / 'simu_imus.bag'
        if not bag.is_file():
            subprocess.run([sys.executable, __file__, 'generate'], check=True)
            bag = Path(marker.read_text().strip()) / 'simu_imus.bag'
    else:
        bag = real_bag(args)
    if not bag.is_file():
        sys.exit('Bag not found: ' + str(bag))
    out = root / 'runs' / args.mode / stamp
    out.mkdir(parents=True)
    log = out / 'run.log'
    print('Playing', bag, flush=True)
    print('Run directory:', out, flush=True)
    launch = pkg / 'launch' / ('mimu-prog-' + args.mode + '.launch')
    params = ['rosbag_path:=' + str(bag), 'output_path:=' + str(out), 'rate:=' + str(args.rate)]
    params.append('config_path:=' + str(configuration(args, out)))
    info = {"bag": str(bag), "mode": args.mode, "imus": args.imus,
            "bias_prior": args.bias_prior, "rate": args.rate,
            "court": args.court if args.mode == "real" else None}
    (out / 'input.json').write_text(json.dumps(info, indent=2))
    finish_process = 'play-'
port = new_master()
import roslaunch
from roslaunch.pmon import ProcessListener

class Playback(ProcessListener):
    stopped = None
    error = None
    def process_died(self, name, code):
        if name.startswith(finish_process):
            self.stopped = time.monotonic()
            if code:
                self.error = name + ' failed'
        if name.startswith('mimu_prog_node-') and self.stopped is None:
            self.error = 'Estimator exited before the bag finished'

watch = Playback()
stdout, stderr = os.dup(1), os.dup(2)
try:
    with log.open('w') as f:
        os.dup2(f.fileno(), 1)
        os.dup2(f.fileno(), 2)
        uuid = roslaunch.rlutil.get_or_generate_uuid(None, False)
        roslaunch.configure_logging(uuid)
        parent = roslaunch.parent.ROSLaunchParent(uuid, [(str(launch),params)],
                            port=port, local_only=True, process_listeners=[watch])
        try:
            parent.start()
            deadline = math.inf if args.visualize else time.monotonic() + 90.0 / args.rate + 30.0
            while not parent.pm.is_shutdown and not watch.error:
                parent.spin_once()
                if watch.stopped is not None and (args.mode == 'generate' or time.monotonic() - watch.stopped > 2.0):
                    break
                if time.monotonic() > deadline:
                    watch.error = 'Playback timed out'
                    break
                time.sleep(0.1)
        finally:
            parent.shutdown()
finally:
    sys.stdout.flush()
    sys.stderr.flush()
    os.dup2(stdout, 1)
    os.dup2(stderr, 2)
    os.close(stdout)
    os.close(stderr)
if args.mode == 'generate':
    if watch.error or watch.stopped is None:
        sys.exit((watch.error or 'Simulation failed') + '. See ' + str(log))
    check_simulation(out, log)
    sys.exit(0)
dest = out / 'mimu_output'
if watch.error or watch.stopped is None or not (dest/'rotation.json').is_file():
    sys.exit((watch.error or 'Estimation failed') + '. See ' + str(log))
rows = json.loads((dest/'rotation.json').read_text())['quat_body_to_world']
json.loads((dest/'splines.json').read_text())
previous = -math.inf
for row in rows:
    t = row['first']
    q = row['second']
    norm2 = sum(q[k] ** 2 for k in ('qx','qy','qz','qw'))
    if not math.isfinite(t) or t <= previous or not math.isclose(norm2,1,abs_tol=1e-6):
        sys.exit('Invalid timestamp or quaternion. See ' + str(log))
    previous = t
if not rows:
    sys.exit('Empty trajectory. See ' + str(log))
(out.parent/'latest.txt').write_text(str(dest) + '\n')
print('Validated %d poses over %.2f s.' % (len(rows),rows[-1]['first']-rows[0]['first']))
print('Output:', dest)
