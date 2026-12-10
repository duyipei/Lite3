#!/usr/bin/env python3
"""Versioned RViz-only transport. No velocity publisher or automatic goal retry."""
import argparse
from array import array
import copy
import json
import os
from pathlib import Path
import shlex
import struct
import subprocess
import sys
import threading
import time
import uuid

from factory_rviz_state import (DisplayQueue, GridCache, LinkGuard, MAX_PAYLOAD,
                               MAX_QUEUE_BYTES, atomic_json, grid_descriptor, same_grid)

HEADER = struct.Struct('!4sHI')
MAGIC = b'L3F2'  # Old peers fail closed; both project-side endpoints must be updated.
REQUEST_ID = struct.Struct('!Q')
INITIALPOSE, HELLO, PONG = 100, 300, 301
REQUEST_BASE, RESPONSE_BASE = 1000, 2000
# Static /map and incremental patches NEVER cross SSH. Costmaps cross as snapshots.
TOPICS = (
    ('/map', 'nav_msgs/msg/OccupancyGrid', 0, True, False),
    ('/tf', 'tf2_msgs/msg/TFMessage', 20, False, False),
    ('/tf_static', 'tf2_msgs/msg/TFMessage', 0, True, False),
    ('/rslidar_points', 'sensor_msgs/msg/PointCloud2', 2, False, False),
    ('/global_costmap/costmap', 'nav_msgs/msg/OccupancyGrid', 1, True, False),
    ('/global_costmap/costmap_updates', 'map_msgs/msg/OccupancyGridUpdate', 0, False, False),
    ('/local_costmap/costmap', 'nav_msgs/msg/OccupancyGrid', 2, True, False),
    ('/local_costmap/costmap_updates', 'map_msgs/msg/OccupancyGridUpdate', 0, False, False),
    ('/plan', 'nav_msgs/msg/Path', 2, False, False),
    ('/local_plan', 'nav_msgs/msg/Path', 5, False, False),
    ('/global_costmap/published_footprint', 'geometry_msgs/msg/PolygonStamped', 2, False, False),
    ('/local_costmap/published_footprint', 'geometry_msgs/msg/PolygonStamped', 2, False, False),
    ('/odom', 'nav_msgs/msg/Odometry', 5, False, False),
    ('/leg_odom2', 'nav_msgs/msg/Odometry', 5, False, False),
    ('/navigate_to_pose/_action/feedback', 'nav2_msgs/action/NavigateToPose_FeedbackMessage', 5, False, False),
    ('/navigate_to_pose/_action/status', 'action_msgs/msg/GoalStatusArray', 2, True, False),
    ('/FollowWaypoints/_action/feedback', 'nav2_msgs/action/FollowWaypoints_FeedbackMessage', 5, False, False),
    ('/FollowWaypoints/_action/status', 'action_msgs/msg/GoalStatusArray', 2, True, False),
)
WIRE_TOPICS = set(range(len(TOPICS))) - {0, 5, 7}
SERVICES = (
    '/navigate_to_pose/_action/send_goal', '/navigate_to_pose/_action/get_result',
    '/navigate_to_pose/_action/cancel_goal', '/FollowWaypoints/_action/send_goal',
    '/FollowWaypoints/_action/get_result', '/FollowWaypoints/_action/cancel_goal',
    '/lifecycle_manager_navigation/is_active', '/lifecycle_manager_localization/is_active',
)
GOAL_SERVICES = {0, 3}


def read_exact(stream, count):
    data = bytearray()
    while len(data) < count:
        part = stream.read(count - len(data))
        if not part:
            raise EOFError('SSH stream closed')
        data.extend(part)
    return bytes(data)


def read_packet(stream):
    magic, ident, size = HEADER.unpack(read_exact(stream, HEADER.size))
    if magic != MAGIC or size > MAX_PAYLOAD:
        raise ValueError('RViz protocol mismatch or oversize frame; requires v2 on both endpoints')
    return ident, read_exact(stream, size)


def write_packet(stream, ident, payload):
    if len(payload) > MAX_PAYLOAD:
        raise ValueError('RViz packet exceeds 32 MiB')
    # Unbuffered SSH pipes may short-write; avoid a second full payload copy.
    for data in (HEADER.pack(MAGIC, ident, len(payload)), payload):
        view = memoryview(data)
        while view:
            count = stream.write(view)
            if count is None or count <= 0:
                raise BrokenPipeError('SSH write made no progress')
            view = view[count:]
    stream.flush()


def validate_direction(side, ident):
    allowed = ident in (HELLO, PONG)
    if side == 'remote':
        allowed |= ident == INITIALPOSE or REQUEST_BASE <= ident < REQUEST_BASE + len(SERVICES)
    else:
        allowed |= ident in WIRE_TOPICS or RESPONSE_BASE <= ident < RESPONSE_BASE + len(SERVICES)
    if not allowed:
        raise ValueError('Packet not in RViz direction allowlist: %s' % ident)


def rpc_types():
    from nav2_msgs.action import NavigateToPose, FollowWaypoints
    from action_msgs.srv import CancelGoal
    from std_srvs.srv import Trigger
    return (NavigateToPose.Impl.SendGoalService, NavigateToPose.Impl.GetResultService,
            CancelGoal, FollowWaypoints.Impl.SendGoalService,
            FollowWaypoints.Impl.GetResultService, CancelGoal, Trigger, Trigger)


def stamp_ns(stamp):
    return stamp.sec * 1000000000 + stamp.nanosec


def run(args):
    import rclpy
    from rclpy.node import Node
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
    from rclpy.serialization import serialize_message, deserialize_message
    from rclpy.task import Future
    from rosidl_runtime_py.utilities import get_message
    from nav2_msgs.action import NavigateToPose, FollowWaypoints

    remote = args.side == 'remote'
    os.environ['RCUTILS_LOGGING_USE_STDOUT'] = '0'
    if not remote and (os.environ.get('ROS_DOMAIN_ID') != '93'
                       or os.environ.get('ROS_LOCALHOST_ONLY') != '1'):
        raise RuntimeError('Local endpoint requires localhost-only domain 93')
    expected = None if remote else json.loads(Path(args.expected_map_file).read_text())
    guard = LinkGuard(expected)
    session = uuid.uuid4().bytes
    session_text = session.hex()
    child = None
    if remote:
        incoming = getattr(sys.stdin.buffer, 'raw', sys.stdin.buffer)
        outgoing = getattr(sys.stdout.buffer, 'raw', sys.stdout.buffer)
    else:
        command = ('source /opt/ros/foxy/setup.bash >/dev/null 2>&1; exec env '
                   'ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp '
                   'RCUTILS_LOGGING_USE_STDOUT=0 PYTHONUNBUFFERED=1 python3 '
                   + shlex.quote(args.remote_script) + ' --side remote')
        child = subprocess.Popen(['ssh', '-T', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=8',
            '-o', 'ServerAliveInterval=3', '-o', 'ServerAliveCountMax=2', '-i', args.key,
            args.robot, command], stdin=subprocess.PIPE, stdout=subprocess.PIPE, bufsize=0)
        incoming, outgoing = child.stdout, child.stdin
    rclpy.init(args=[])
    node = Node('factory_rviz_ssh_' + args.side)
    group = ReentrantCallbackGroup()
    kinds = rpc_types()
    stop = threading.Event()
    errors, publishers, message_types, clients = [], {}, {}, {}
    pending, inflight, sent_goals = {}, {}, set()
    buffered, last_flush, transforms = {}, {}, {1: {}, 2: {}}
    grids, grid_messages = {4: GridCache(), 6: GridCache()}, {}
    map_info = [None]
    peer = {'session': None, 'expected': None, 'services': [], 'last': None, 'rtt': None,
            'navigation_active': False, 'localization_active': False}
    lifecycle_reads, lifecycle_values = {}, {6: False, 7: False}
    ping_times, sequence, ping_sequence = {}, [0], [0]
    diagnostic_times = {}
    first = set()
    started = time.monotonic()

    def log_diagnostic(entry):
        # Bound log frequency but retain per-reason counts and precise dimensions.
        entry['side'] = args.side
        key = (entry['queue'], entry['reason'], entry['topic_id'])
        now = time.monotonic()
        if now - diagnostic_times.get(key, -100) >= 2:
            diagnostic_times[key] = now
            if entry['reason'] != 'coalesced':
                node.get_logger().warn('RVIZ_QUEUE ' + json.dumps(entry, sort_keys=True))

    # Combined RX + TX payload budget is 64 MiB, including active I/O packets.
    tx = DisplayQueue(max_bytes=MAX_QUEUE_BYTES // 2,
                      diagnostic=lambda entry: log_diagnostic(dict(entry, queue='tx')))
    rx = DisplayQueue(max_bytes=MAX_QUEUE_BYTES // 2,
                      diagnostic=lambda entry: log_diagnostic(dict(entry, queue='rx')))

    def fail(error):
        errors.append(str(error))
        stop.set()

    def put(ident, data, control=False, age=1.0, key=None, token=None):
        ok = tx.put(ident, data, control, age, key, token)
        if not ok and control:
            fail('control queue limit; request not replayed; ' + json.dumps(tx.snapshot()))
        return ok

    def read_uncertain():
        if remote:
            return False
        try:
            saved = json.loads(Path(args.delivery_file).read_text())
            return bool(saved.get('uncertain') or (saved.get('sent_unacknowledged')
                        and saved.get('session') != session_text))
        except (OSError, ValueError):
            return False

    guard.uncertain = read_uncertain()

    def save_delivery(uncertain=False):
        if not remote:
            atomic_json(args.delivery_file, {'uncertain': uncertain,
                'sent_unacknowledged': sorted(sent_goals), 'session': session_text}, durable=True)

    def live():
        return (peer['last'] is not None and time.monotonic() - peer['last'] <= 3
                and peer['session'] is not None)

    def ready(stamp, require_navigation=True):
        return (live() and guard.allow(stamp) and peer['rtt'] is not None
                and peer['rtt'] <= 1.0 and (not require_navigation
                or (peer['services'] and peer['services'][0])))

    def status(reason=None):
        if remote:
            return
        guard.uncertain = read_uncertain()
        enabled = ready(max(guard.ready_wall_ns, 1))
        state = 'READY' if enabled else ('SYNCING' if live() else 'DISCONNECTED')
        why = reason or guard.reason
        if guard.uncertain:
            state, why = 'GOAL_STATE_UNKNOWN', 'Check/cancel robot goal, then explicitly acknowledge locally'
        elif live() and peer['rtt'] is not None and peer['rtt'] > 1:
            state, why = 'DEGRADED', 'Round trip exceeds 1 second; new goals blocked'
        if stop.is_set():
            state, enabled = 'DISCONNECTED', False
        atomic_json(args.state_file, {'state': state, 'reason': why,
            'goal_enabled': enabled and not guard.uncertain,
            'updated_monotonic': time.monotonic(), 'session': session_text,
            'map_matches': guard.map_matches, 'rtt_seconds': peer['rtt'],
            'link_live': bool(live() and not stop.is_set()),
            'initialpose_enabled': bool(ready(max(guard.ready_wall_ns, 1), False)),
            'navigation_active': bool(live() and peer['navigation_active']),
            'localization_active': bool(live() and peer['localization_active']),
            'tx_queue': tx.snapshot(), 'rx_queue': rx.snapshot()})

    def qos(latched=False, sensor=False):
        return QoSProfile(depth=1 if sensor or latched else 10,
            durability=DurabilityPolicy.TRANSIENT_LOCAL if latched else DurabilityPolicy.VOLATILE,
            reliability=ReliabilityPolicy.BEST_EFFORT if sensor else ReliabilityPolicy.RELIABLE)

    def source(ident):
        def callback(message):
            now = time.monotonic()
            if ident == 0:
                origin = message.info.origin
                map_info[0] = grid_descriptor(message.data, message.info.width, message.info.height,
                    message.info.resolution, [origin.position.x, origin.position.y, origin.position.z],
                    [origin.orientation.x, origin.orientation.y, origin.orientation.z, origin.orientation.w],
                    message.header.frame_id)
                return  # Hash/geometry only. The 8 MiB static grid never goes over SSH.
            if ident in (5, 7):
                base = ident - 1
                if not grids[base].patch(message.x, message.y, message.width, message.height,
                                          message.data, message.header.frame_id):
                    buffered.pop(base, None)
                    grid_messages.pop(base, None)
                    node.get_logger().warn('RVIZ_COSTMAP invalid patch; waiting for a new complete base')
                    return
                grid_messages[base].data = grids[base].data
                grid_messages[base].header = message.header
                buffered[base] = (grid_messages[base], now)
            elif ident in grids:
                if not grids[ident].full(message.info.width, message.info.height, message.data,
                                         message.header.frame_id):
                    buffered.pop(ident, None)
                    node.get_logger().warn('RVIZ_COSTMAP invalid/oversize complete base dropped')
                    return
                grid_messages[ident] = message
                buffered[ident] = (message, now)
            elif ident in transforms:
                for transform in message.transforms:
                    key = transform.child_frame_id
                    old = transforms[ident].get(key)
                    if old and stamp_ns(transform.header.stamp) < stamp_ns(old[0].header.stamp):
                        continue
                    if len(transforms[ident]) < 256 or key in transforms[ident]:
                        transforms[ident][key] = (transform, now)
                message.transforms = [t for t, received in transforms[ident].values()
                                      if ident == 2 or now - received <= 2]
                buffered[ident] = (message, now)
            else:
                buffered[ident] = (message, now)
        return callback

    for ident, (name, type_name, rate, latched, unused) in enumerate(TOPICS):
        if ident == 14:
            kind = NavigateToPose.Impl.FeedbackMessage
        elif ident == 16:
            kind = FollowWaypoints.Impl.FeedbackMessage
        else:
            kind = get_message(type_name)
        message_types[ident] = kind
        if remote:
            node.create_subscription(kind, name, source(ident), qos(latched, ident in (1, 3)))
        elif ident in WIRE_TOPICS:
            publishers[ident] = node.create_publisher(kind, name, qos(latched))
    pose_type = get_message('geometry_msgs/msg/PoseWithCovarianceStamped')
    if remote:
        publishers[INITIALPOSE] = node.create_publisher(pose_type, '/initialpose', 10)
    else:
        def initial_pose(message):
            if not ready(stamp_ns(message.header.stamp), False):
                node.get_logger().warn('Initial pose rejected: link/map not ready; no buffering')
                return
            put(INITIALPOSE, session + serialize_message(message), True, .5)
        node.create_subscription(pose_type, '/initialpose', initial_pose, 10)

    def rejected(index):
        response = kinds[index].Response()
        if index in (2, 5):
            response.return_code = 1  # ERROR_REJECTED; no fictitious cancellation acknowledgement.
        return response

    def service_callback(index):
        async def call(request, response):
            if stop.is_set() or not live() or len(pending) >= 16:
                return rejected(index)
            if index in (6, 7) and not guard.map_matches:
                return rejected(index)
            if index in GOAL_SERVICES:
                goal = request.goal  # Native Action SendGoal service wraps the action payload.
                pose = goal.pose if index == 0 else (goal.poses[0] if goal.poses else None)
                if pose is None or not ready(stamp_ns(pose.header.stamp)):
                    node.get_logger().warn('Goal rejected: disconnected, stale epoch, map mismatch or uncertain delivery')
                    return rejected(index)
            sequence[0] += 1
            number = sequence[0]
            future = Future()
            pending[number] = {'index': index, 'future': future, 'created': time.monotonic(),
                               'sent': False, 'epoch': guard.epoch}
            deadline = .75 if index in GOAL_SERVICES else (2 if index in (6, 7) else None)
            try:
                if not put(REQUEST_BASE + index, session + REQUEST_ID.pack(number)
                           + serialize_message(request), True, deadline, token=number):
                    return rejected(index)
                return await future
            finally:
                pending.pop(number, None)
        return call

    for index, (name, kind) in enumerate(zip(SERVICES, kinds)):
        if remote:
            clients[index] = node.create_client(kind, name, callback_group=group)
        elif index < 6:
            node.create_service(kind, name, service_callback(index), callback_group=group)

    def reply(index, number, response):
        put(RESPONSE_BASE + index, REQUEST_ID.pack(number) + serialize_message(response), True, None)

    def received_request(index, number, data):
        if stop.is_set() or not live() or len(inflight) >= 16 or not clients[index].service_is_ready():
            reply(index, number, rejected(index))
            return
        if index in GOAL_SERVICES and not same_grid(map_info[0], peer['expected']):
            reply(index, number, rejected(index))
            return
        request = deserialize_message(data, kinds[index].Request)
        future = clients[index].call_async(request)
        inflight[number] = future
        def completed(done):
            inflight.pop(number, None)
            try:
                reply(index, number, done.result())
            except Exception as error:
                fail(error)
        future.add_done_callback(completed)

    def reader():
        try:
            while not stop.is_set():
                ident, payload = read_packet(incoming)
                validate_direction(args.side, ident)
                control = ident in (HELLO, PONG, INITIALPOSE) or ident >= REQUEST_BASE
                age = None if control else (2 if ident in (2, 4, 6, 8, 15, 17) else .75)
                if not rx.put(ident, payload, control, age,
                              key=ident if ident in (HELLO, PONG) else None) and control:
                    fail('receive control limit; ' + json.dumps(rx.snapshot()))
        except Exception as error:
            fail(error)

    def writer():
        try:
            while not stop.is_set():
                packet = tx.take()
                if packet is None:
                    continue
                try:
                    entry = pending.get(packet.token) if not remote else None
                    if entry is not None:
                        entry['sent'] = True
                        if entry['index'] in GOAL_SERVICES:
                            sent_goals.add(str(packet.token))
                            save_delivery()
                    write_packet(outgoing, packet.ident, packet.payload)
                finally:
                    tx.done(packet)
        except Exception as error:
            fail(error)

    def handle(ident, payload):
        if ident in (HELLO, PONG):
            info = json.loads(payload)
            if info.get('version') != 2:
                raise ValueError('Peer protocol version must be 2')
            if ident == HELLO:
                tag = bytes.fromhex(info['session'])
                if len(tag) != 16:
                    raise ValueError('Invalid session tag')
                peer.update(session=tag, expected=info.get('expected'), services=info.get('services', []),
                            navigation_active=bool(info.get('navigation_active')),
                            localization_active=bool(info.get('localization_active')))
                put(PONG, json.dumps({'version': 2, 'session': info['session'], 'ping': info['ping']}).encode(),
                    True, 1, key='pong')
                if not remote and info.get('map') is not None:
                    if not guard.connected or not same_grid(info['map'], map_info[0]):
                        map_info[0] = info['map']
                        guard.handshake(info['map'], node.get_clock().now().nanoseconds)
            elif info.get('session') == session_text and info.get('ping') in ping_times:
                peer['last'] = time.monotonic()
                peer['rtt'] = peer['last'] - ping_times.pop(info['ping'])
                guard.heartbeat()
            return
        if remote:
            if len(payload) < 16 or payload[:16] != peer['session']:
                raise ValueError('Old or unauthenticated session control dropped')
            payload = payload[16:]
            if ident == INITIALPOSE:
                if live() and same_grid(map_info[0], peer['expected']):
                    publishers[INITIALPOSE].publish(deserialize_message(payload, pose_type))
                return
            number = REQUEST_ID.unpack(payload[:8])[0]
            received_request(ident - REQUEST_BASE, number, payload[8:])
        elif ident >= RESPONSE_BASE:
            number = REQUEST_ID.unpack(payload[:8])[0]
            if number not in pending:
                return
            entry = pending[number]
            index = entry['index']
            if ident != RESPONSE_BASE + index:
                raise ValueError('RPC response type mismatch')
            response = deserialize_message(payload[8:], kinds[index].Response)
            if index in GOAL_SERVICES:
                sent_goals.discard(str(number))
                save_delivery(guard.uncertain)
            if not entry['future'].done():
                entry['future'].set_result(response)
            node.get_logger().info('RVIZ_RPC index=%d id=%d elapsed_ms=%.1f' % (
                index, number, 1000 * (time.monotonic() - entry['created'])))
        else:
            publishers[ident].publish(deserialize_message(payload, message_types[ident]))
            if ident not in first:
                first.add(ident)
                node.get_logger().info('First native message: ' + TOPICS[ident][0])

    def tick():
        if stop.is_set():
            return
        try:
            for unused in range(32):
                packet = rx.take(timeout=0)
                if packet is None:
                    break
                try:
                    handle(packet.ident, packet.payload)
                finally:
                    rx.done(packet)
            now = time.monotonic()
            if remote:
                for ident, (message, received) in list(buffered.items()):
                    rate = TOPICS[ident][2]
                    if rate and now - last_flush.get(ident, -100) < 1 / rate:
                        continue
                    buffered.pop(ident, None)
                    last_flush[ident] = now
                    if ident != 2 and now - received > 1:
                        continue
                    put(ident, serialize_message(message), False,
                        2 if ident in (2, 4, 6, 8, 15, 17) else .75)
            for number, entry in list(pending.items()):
                if entry['index'] in (6, 7) and now - entry['created'] > 3:
                    if not entry['future'].done():
                        entry['future'].set_result(rejected(entry['index']))
                if not entry['sent'] and now - entry['created'] > 2 and not tx.contains_token(number):
                    if not entry['future'].done():
                        entry['future'].set_result(rejected(entry['index']))
            if (peer['last'] is not None and now - peer['last'] > 3) or (peer['last'] is None and now - started > 12):
                fail('peer heartbeat timeout; all old queues discarded')
        except Exception as error:
            fail(error)

    def heartbeat():
        if stop.is_set():
            return
        if remote:
            for index in (6, 7):
                old = lifecycle_reads.get(index)
                if old and time.monotonic() - old[1] > 2:
                    clients[index].remove_pending_request(old[0])
                    lifecycle_reads.pop(index, None)
                    lifecycle_values[index] = False
                if index not in lifecycle_reads and clients[index].service_is_ready():
                    future = clients[index].call_async(kinds[index].Request())
                    lifecycle_reads[index] = (future, time.monotonic())
                    def done(value, index=index):
                        lifecycle_reads.pop(index, None)
                        try:
                            lifecycle_values[index] = bool(value.result().success)
                        except Exception:
                            lifecycle_values[index] = False
                    future.add_done_callback(done)
        ping_sequence[0] += 1
        ping_times[ping_sequence[0]] = time.monotonic()
        while len(ping_times) > 8:
            ping_times.pop(next(iter(ping_times)))
        info = {'version': 2, 'session': session_text, 'ping': ping_sequence[0],
                'map': map_info[0] if remote else None, 'expected': expected,
                'navigation_active': lifecycle_values[6], 'localization_active': lifecycle_values[7],
                'services': [c.service_is_ready() for c in clients.values()] if remote else []}
        put(HELLO, json.dumps(info).encode(), True, 1, key='hello')
        status()

    threads = [threading.Thread(target=reader, daemon=True), threading.Thread(target=writer, daemon=True)]
    for thread in threads:
        thread.start()
    node.create_timer(.02, tick, callback_group=group)
    node.create_timer(.5, heartbeat, callback_group=group)
    node.get_logger().info('Factory RViz v2 transport started: ' + args.side)
    try:
        heartbeat()
        while rclpy.ok() and not stop.is_set():
            rclpy.spin_once(node, timeout_sec=.1)
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        guard.disconnect(errors[0] if errors else 'closed')
        if not remote:
            if sent_goals:
                guard.uncertain = True
                save_delivery(True)
            status(errors[0] if errors else 'closed')
            # Foxy waits for running async service callbacks during shutdown.
            # Resolve them explicitly; otherwise a lost GetResult/SendGoal reply
            # can leave the transport stuck in rclpy.shutdown indefinitely.
            for entry in list(pending.values()):
                if not entry['future'].done():
                    entry['future'].set_result(rejected(entry['index']))
            deadline = time.monotonic() + .75
            while pending and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=.01)
        tx.clear(); rx.clear()
        if child is not None:
            # Closing stdin can block behind a writer; terminate our SSH first.
            child.terminate()
            try:
                child.wait(timeout=3)
            except subprocess.TimeoutExpired:
                child.kill(); child.wait(timeout=2)
        for thread in threads:
            thread.join(timeout=.3)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        if errors:
            print('RVIZ_LINK_CLOSED ' + errors[0], file=sys.stderr, flush=True)
    return 1 if errors else 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--side', choices=('local', 'remote'), default='local')
    parser.add_argument('--robot', default='ysc@10.119.1.171')
    parser.add_argument('--key', default='/home/duyipei/.ssh/id_ed25519_cyberdog')
    parser.add_argument('--remote-script', default='/home/ysc/lite3_patrol_project/scripts/factory_rviz_transport.py')
    parser.add_argument('--expected-map-file')
    parser.add_argument('--state-file')
    parser.add_argument('--delivery-file')
    args = parser.parse_args()
    if args.side == 'local' and not all([args.expected_map_file, args.state_file, args.delivery_file]):
        parser.error('Local endpoint requires map descriptor, status and delivery files')
    return run(args)


if __name__ == '__main__':
    raise SystemExit(main())
