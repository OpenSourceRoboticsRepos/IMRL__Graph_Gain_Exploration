#!/usr/bin/env python3
"""Records the development environment's own metrics (visualizationTools):
/explored_volume (m^3), /traveling_distance (m), /time_duration (s since the vehicle first moved)
and the planner's /runtime (planning time per iteration, published in seconds, printed in ms).
The planner has no completion topic: run_demo.sh touches /tmp/demo/finished when the planner prints
"Exploration completed". Also stops like the paper when the vehicle moved < 10 m in 300 s (stalled)
or at TIMEOUT. Prints progress lines and a FINAL line; writes /tmp/demo/status."""
import os, rospy
from std_msgs.msg import Float32

S = dict(vol=0.0, dist=0.0, t=0.0, rt=[])

def main():
    rospy.init_node('demo_metrics')
    timeout = float(os.environ.get('TIMEOUT', '3600'))
    period = float(os.environ.get('PRINT_EVERY', '60'))
    rospy.Subscriber('/explored_volume', Float32, lambda m: S.__setitem__('vol', m.data))
    rospy.Subscriber('/traveling_distance', Float32, lambda m: S.__setitem__('dist', m.data))
    rospy.Subscriber('/time_duration', Float32, lambda m: S.__setitem__('t', m.data))
    rospy.Subscriber('/runtime', Float32, lambda m: S['rt'].append(m.data * 1000.0) if m.data > 0 else None)
    status = 'timeout'
    next_print = period
    curve = open('/tmp/demo/curve.csv', 'w'); curve.write('time_s,distance_m,volume_m3\n')
    hist = []
    r = rospy.Rate(1.0)
    last = -1
    while not rospy.is_shutdown():
        r.sleep()
        if int(S['t']) != last:
            last = int(S['t']); curve.write('%.1f,%.2f,%.1f\n' % (S['t'], S['dist'], S['vol'])); curve.flush()
            hist.append((S['t'], S['dist']))
        if S['t'] >= next_print:
            rt = S['rt'][-20:]
            print('[metrics] t=%.0fs dist=%.1fm explored_volume=%.0fm3 planner_runtime=%.0fms' %
                  (S['t'], S['dist'], S['vol'], sum(rt) / len(rt) if rt else -1), flush=True)
            next_print += period
        if os.path.exists('/tmp/demo/finished'):
            print('[metrics] exploration completed at t=%.1fs dist=%.1fm volume=%.0fm3' % (S['t'], S['dist'], S['vol']), flush=True)
            status = 'finished'; break
        old = [d for (t, d) in hist if t <= S['t'] - 300.0]
        if old and S['dist'] - old[-1] < 10.0:
            print('[metrics] stalled: < 10 m in the last 300 s', flush=True)
            status = 'stalled'; break
        if S['t'] >= timeout:
            break
        if os.path.exists('/tmp/demo/stop'):
            status = 'stopped'; break
    rt = S['rt']
    print('[metrics] FINAL t=%.1fs dist=%.1fm explored_volume=%.0fm3 efficiency=%.1fm3/s mean_planner_runtime=%.0fms (n=%d)' %
          (S['t'], S['dist'], S['vol'], S['vol'] / S['t'] if S['t'] > 0 else 0, sum(rt) / len(rt) if rt else -1, len(rt)), flush=True)
    open('/tmp/demo/status', 'w').write(status)

if __name__ == '__main__':
    main()
