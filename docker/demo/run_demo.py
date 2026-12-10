#!/usr/bin/env python
# Drives the headless PUTN simulation demo (ROS Melodic, Python 2):
#  1. waits for the A-LOAM pose (TF world->base_link) and the PF-RRT* tree,
#  2. starts the upstream keyboard controller (putn_mpc/scripts/controller.py) in a pseudo-terminal,
#  3. publishes a 3D goal on /goal (what rviz "3D Goal" would do) and presses 'i' (autonomous mode),
#  4. monitors the robot until it is within GOAL_TOL of the goal or TIMEOUT expires.
from __future__ import print_function
import os, pty, sys, time, threading, subprocess, math
import rospy, tf
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Float32MultiArray
from visualization_msgs.msg import Marker

SCENE = os.environ.get('SCENE', 'map1')
GOAL_X = float(os.environ.get('GOAL_X', '5.0'))
GOAL_Y = float(os.environ.get('GOAL_Y', '0.0'))
TIMEOUT = float(os.environ.get('TIMEOUT', '300'))
GOAL_TOL = float(os.environ.get('GOAL_TOL', '1.0'))

state = {'global_path': 0, 'gpr': 0, 'local_plan': 0, 'tree': 0}


def cnt(key):
    def cb(msg):
        state[key] += 1
    return cb


def wall_wait(cond, timeout, what):
    t0 = time.time()
    while time.time() - t0 < timeout and not rospy.is_shutdown():
        if cond():
            return True
        time.sleep(0.5)
    print('[demo] timeout waiting for %s' % what)
    return False


def main():
    # wait for master
    import rosgraph
    t0 = time.time()
    while not rosgraph.is_master_online():
        if time.time() - t0 > 60:
            print('[demo] RESULT: FAIL (no ROS master)')
            return 1
        time.sleep(1)
    rospy.init_node('putn_demo_driver', disable_signals=True)
    rospy.Subscriber('/global_planning_node/global_path', Float32MultiArray, cnt('global_path'))
    rospy.Subscriber('/surf_predict_pub', Float32MultiArray, cnt('gpr'))
    rospy.Subscriber('/local_plan', Float32MultiArray, cnt('local_plan'))
    rospy.Subscriber('/global_planning_node/tree_vis', Marker, cnt('tree'))
    goal_pub = rospy.Publisher('/goal', PoseStamped, queue_size=1, latch=True)
    listener = tf.TransformListener()

    def pose():
        try:
            (t, r) = listener.lookupTransform('world', 'base_link', rospy.Time(0))
            return t
        except Exception:
            return None

    if not wall_wait(lambda: pose() is not None, 180, 'TF world->base_link (A-LOAM)'):
        print('[demo] RESULT: FAIL (no localization)')
        return 1
    print('[demo] A-LOAM pose available: %s' % str(pose()))

    # upstream controller.py needs a tty on stdin (termios); give it a pty
    master, slave = pty.openpty()
    ctrl_log = open('/tmp/controller.log', 'w')
    ctrl = subprocess.Popen(['rosrun', 'local_planner', 'controller.py'],
                            stdin=slave, stdout=ctrl_log, stderr=subprocess.STDOUT)

    # Upstream README: "use the keyboard to control the robot ... until RRT tree generation".
    # The lidar cannot see the ground under the robot at start, so the start point cannot be
    # projected onto the map; drive a little (keys w/x = +/-0.2 m/s, s = stop) until the tree appears.
    wall_wait(lambda: state['tree'] > 0, 15, 'PF-RRT* tree (before teleop)')
    moves = [b'w', b'x', b'x', b'w']
    k = 0
    while state['tree'] == 0 and k < 8:
        key = moves[k % len(moves)]
        print('[demo] teleop: key %s for 4 s (tree not yet built)' % key.decode())
        os.write(master, key)
        time.sleep(4.0)
        os.write(master, b's')
        wall_wait(lambda: state['tree'] > 0, 6, 'PF-RRT* tree')
        k += 1
    if state['tree'] == 0:
        print('[demo] RESULT: FAIL (no PF-RRT* tree)')
        return 1
    time.sleep(5.0)  # let the tree grow a bit (upstream: wait "until RRT tree generation")
    print('[demo] PF-RRT* tree messages: %d' % state['tree'])

    start = pose()
    g = PoseStamped()
    g.header.frame_id = 'world'
    g.header.stamp = rospy.Time.now()
    g.pose.position.x, g.pose.position.y, g.pose.position.z = GOAL_X, GOAL_Y, 0.0
    g.pose.orientation.w = 1.0
    goal_pub.publish(g)
    print('[demo] goal sent: (%.2f, %.2f); start (%.2f, %.2f, %.2f), dist %.2f m' % (
        GOAL_X, GOAL_Y, start[0], start[1], start[2], math.hypot(GOAL_X - start[0], GOAL_Y - start[1])))

    if not wall_wait(lambda: state['gpr'] > 0, 60, 'global path + GPR'):
        print('[demo] RESULT: FAIL (no global path / GPR output)')
        ctrl.kill()
        return 1
    print('[demo] global path msgs %d, GPR msgs %d' % (state['global_path'], state['gpr']))

    os.write(master, b'i')  # switch to autonomous navigation mode
    print('[demo] autonomous mode on')

    t0 = time.time()
    last = start
    travelled = 0.0
    reached = False
    min_d = 1e9
    while time.time() - t0 < TIMEOUT:
        time.sleep(1.0)
        p = pose()
        if p is None:
            continue
        travelled += math.hypot(p[0] - last[0], p[1] - last[1])
        last = p
        d = math.hypot(GOAL_X - p[0], GOAL_Y - p[1])
        min_d = min(min_d, d)
        if int(time.time() - t0) % 10 == 0:
            print('[demo] t=%3ds pos=(%.2f, %.2f, %.2f) dist_to_goal=%.2f travelled=%.2f local_plans=%d'
                  % (time.time() - t0, p[0], p[1], p[2], d, travelled, state['local_plan']))
        if d < GOAL_TOL:
            reached = True
            break
    el = time.time() - t0
    os.write(master, b'q')
    time.sleep(0.5)
    ctrl.kill()
    p = last
    print('[demo] final pos=(%.2f, %.2f, %.2f) dist_to_goal=%.2f min_dist=%.2f travelled=%.2f m in %.0f s'
          % (p[0], p[1], p[2], math.hypot(GOAL_X - p[0], GOAL_Y - p[1]), min_d, travelled, el))
    print('[demo] global_path msgs=%d gpr msgs=%d local_plan msgs=%d' % (
        state['global_path'], state['gpr'], state['local_plan']))
    if reached:
        print('[demo] RESULT: PASS (scene %s, goal reached within %.1f m in %.0f s)' % (SCENE, GOAL_TOL, el))
        return 0
    print('[demo] RESULT: FAIL (goal not reached in %.0f s)' % TIMEOUT)
    return 1


if __name__ == '__main__':
    sys.exit(main())
