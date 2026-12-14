# Unlanded Trader idea (2026-12-08): forward-only MPPI on route legs

**Problem:** in the native CoppeliaSim traffic runs on 12-08, the car's reversible Nav2 MPPI controller sometimes backed up
0.1-0.47 m about 2 m before a post's staging point, giving away distance on the route.

**This idea (never merged):** add a second copy of the tuned MPPI with `vx_min = 0` (`FollowPathForward`) and use it for
every route, prestage, hold and exit goal. Hand the reversible `FollowPath` only the staging goal, and only once the car
is inside the staging reverse zone (minus 0.1 m), where the final line-up may need a short reverse.

**What landed instead:** reversing was limited and checked by the departure policy and trader2d gates
(`route_reverse_limit_m`, `staging_reverse_zone_m`, undock `reverse_limit_m`; see docs/SHARED_NOTES.md and
`trader_departure.py`). The other four commits from the same scratch copy (traffic yielding beside a busy lane,
stepping off the run-in with a forward arc, K2 docs/tests) were redone and merged via sim/trader K2 (632a5bf) and later
Trader commits, so only this one is kept here.

Source: desktop `_scratch/trader_dev` commit 0364441 (pruned 2026-12-14). The patch below applies to sim/trader of 12-08 and is
for reference only.

```diff
From 0364441444e794d8613b162cf0134bdb64e4f9a2
Subject: Trader: forward-only MPPI on route legs, reversible only inside the staging reverse zone


diff --git a/ros2_ws/src/robot_navigation/robot_navigation/event_common.py b/ros2_ws/src/robot_navigation/robot_navigation/event_common.py
index f057adb..aa54f90 100644
--- a/ros2_ws/src/robot_navigation/robot_navigation/event_common.py
+++ b/ros2_ws/src/robot_navigation/robot_navigation/event_common.py
@@ -58,6 +58,7 @@ class Decision:
     speed_limit: float|None=None
     result: str=''
     goal_checker: str='goal_checker'
+    controller: str='FollowPath'      # FollowPathForward (sim Trader): the same MPPI with vx_min 0, cannot reverse
 
 
 def corners(pose,length,width):
diff --git a/ros2_ws/src/robot_navigation/robot_navigation/event_node.py b/ros2_ws/src/robot_navigation/robot_navigation/event_node.py
index a6b3137..f420059 100644
--- a/ros2_ws/src/robot_navigation/robot_navigation/event_node.py
+++ b/ros2_ws/src/robot_navigation/robot_navigation/event_node.py
@@ -109,6 +109,7 @@ class EventNode(Node):
         self.planner=None
         if role=='trader' and self.get_parameter('use_sim_time').value:
             self.planner=self.create_publisher(String,'/planner_selector',selector_qos)
+            self.controller=self.create_publisher(String,'/controller_selector',selector_qos)
         self.motion=None
         self.nav_command=None;self.input={};self.input_wall=-math.inf;self.start_time=None
         self.map=None;self.map_wall=-math.inf;self.geofence=None;self.map_future=None;self.pending_fence=None
@@ -266,6 +267,7 @@ class EventNode(Node):
             if self.planner is not None:
                 planner_id='DockApproach' if decision.goal_checker=='staging_goal_checker' else 'GridBased'
                 self.planner.publish(String(data=planner_id))
+                self.controller.publish(String(data=decision.controller))
             if decision.geofence and not inside(decision.goal):self.cancel();self.zero();return
             key=tuple(round(v,2) for v in decision.goal)
             if self.goal_key!=key and now-self.last_goal_time>=1.:
diff --git a/ros2_ws/src/robot_navigation/robot_navigation/parameters.py b/ros2_ws/src/robot_navigation/robot_navigation/parameters.py
index 7163b23..35b1bb9 100644
--- a/ros2_ws/src/robot_navigation/robot_navigation/parameters.py
+++ b/ros2_ws/src/robot_navigation/robot_navigation/parameters.py
@@ -74,6 +74,11 @@ def event_parameters(parameters, *, trader_staging=False):
         planner=parameters['planner_server']['ros__parameters']
         planner['planner_plugins']=[*planner['planner_plugins'],'DockApproach']
         planner['DockApproach']=dict(planner['GridBased'],motion_model_for_search='DUBIN')
+        # Forward-only copy of the tuned MPPI for route legs: the Dubins paths above are forward, but the reversible
+        # controller still backed up 0.1-0.47 m about 2 m from staging (native traffic runs, 2026-12-08)
+        control=parameters['controller_server']['ros__parameters']
+        control['controller_plugins']=[*control['controller_plugins'],'FollowPathForward']
+        control['FollowPathForward']=dict(control['FollowPath'],vx_min=0.)
     controller=parameters['controller_server']['ros__parameters']
     controller['goal_checker_plugins']=['goal_checker','staging_goal_checker']
     controller['staging_goal_checker']=dict(plugin='nav2_controller::StoppedGoalChecker',stateful=False,
diff --git a/ros2_ws/src/robot_navigation/robot_navigation/trader.py b/ros2_ws/src/robot_navigation/robot_navigation/trader.py
index 021fd42..8c82644 100644
--- a/ros2_ws/src/robot_navigation/robot_navigation/trader.py
+++ b/ros2_ws/src/robot_navigation/robot_navigation/trader.py
@@ -64,6 +64,7 @@ RUN_IN_M=2.5                 # the run-in other robots use: opening to staging +
                              # on it at the prestage point put us in an arriving robot's path (native traffic, post_1)
 ASIDE_NEAR_M=3.5             # within this of staging, leave the run-in with a pivot + forward drive (open loop, no
 ASIDE_SPEED_MPS=.25          # forward arc, no reversing; Nav2 backed 0.4 m 2.1 m from staging there) instead of a Nav2 hold goal
+REVERSE_ZONE_MARGIN_M=.1     # hand the reversible controller the staging goal only this far inside the reverse zone
 RESUME_CLEAR_S=1.             # once waiting, the lane must stay free this long before we go (tracks flicker)
 INCOMING_S=8.                # a moving robot predicted (constant velocity) to reach the lane within this time counts too
 HOLD_OUT_M=3.2               # holding point: this far out along the post axis from staging (past the 2 m prestage)...
@@ -297,8 +298,18 @@ class TradingPost:
         d=self._tick(o)
         if d.velocity and d.state in ('UNDOCK','DEPART_TURN','DEPART_PULL','DEPART_ALIGN','WAIT_POST') and self.yield_needed(o,d.velocity):
             return Decision('YIELD',velocity=(0.,0.),result='yield to robot ('+d.state+')')
+        if d.goal:d.controller=self.route_controller(o,d.goal)
         return d
 
+    def route_controller(self,o,goal):
+        """Nav2 controller for a goal: the reversible MPPI only for the staging goal once inside the staging reverse
+        zone (the final line-up may need a short reverse); every other goal - route, prestage, hold, exit - uses the
+        forward-only copy, so the car never gives away distance on the route."""
+        post=self.posts.get(self.order[0]) if self.order else None
+        zone=(self.departure_policy['staging_reverse_zone_m'] if self.departure_policy else 1.1)-REVERSE_ZONE_MARGIN_M
+        if post and distance(goal,post['staging'])<.01 and distance(o.pose,post['staging'])<zone:return 'FollowPath'
+        return 'FollowPathForward'
+
     def _tick(self,o):
         if self.time_limit is not None and o.now>=self.time_limit:
             return Decision('DONE',velocity=(0.,0.),result='heat_timeout')
diff --git a/ros2_ws/src/robot_navigation/test/test_live_configuration.py b/ros2_ws/src/robot_navigation/test/test_live_configuration.py
index 3d96abc..476066e 100644
--- a/ros2_ws/src/robot_navigation/test/test_live_configuration.py
+++ b/ros2_ws/src/robot_navigation/test/test_live_configuration.py
@@ -56,9 +56,14 @@ class LiveConfiguration(unittest.TestCase):
         self.assertEqual(planners['planner_plugins'],['GridBased','DockApproach'])
         self.assertEqual(planners['GridBased'],baseline)
         self.assertEqual(planners['DockApproach'],dict(baseline,motion_model_for_search='DUBIN'))
-        self.assertEqual(configured['controller_server']['ros__parameters']['FollowPath'],
-                         original['controller_server']['ros__parameters']['FollowPath'])
+        controller=configured['controller_server']['ros__parameters']
+        self.assertEqual(controller['FollowPath'],original['controller_server']['ros__parameters']['FollowPath'])
+        # forward-only route copy: identical tuning, only vx_min 0
+        self.assertEqual(controller['controller_plugins'],['FollowPath','FollowPathForward'])
+        self.assertEqual(controller['FollowPathForward'],dict(controller['FollowPath'],vx_min=0.))
+        self.assertLess(controller['FollowPath']['vx_min'],0.)
         self.assertNotIn('DockApproach',event_parameters(original)['planner_server']['ros__parameters'])
+        self.assertNotIn('FollowPathForward',event_parameters(copy.deepcopy(original))['controller_server']['ros__parameters'])
 
     def test_event_precision_does_not_replace_measured_motion_limits(self):
         original=render(self.template,self.geometry,self.cad,'grass')
diff --git a/ros2_ws/src/robot_navigation/test/test_trader_traffic.py b/ros2_ws/src/robot_navigation/test/test_trader_traffic.py
index afb61e5..5883f69 100644
--- a/ros2_ws/src/robot_navigation/test/test_trader_traffic.py
+++ b/ros2_ws/src/robot_navigation/test/test_trader_traffic.py
@@ -137,6 +137,25 @@ class OccupiedPost(unittest.TestCase):
         self.assertEqual(core.tick(Observation(0., self.far, occupied_posts={'post_1'})).state, 'REORDER')
 
 
+class RouteController(unittest.TestCase):
+    def test_forward_only_except_the_final_line_up(self):
+        post = BY_ID['post_1']
+        nx, ny = post['outward']
+        x, y, yaw = post['staging']
+        core = two_posts()
+        far = core.tick(Observation(0., (0., 0., 0.)))                      # route to the prestage waypoint
+        self.assertIsNotNone(far.goal)
+        self.assertEqual(far.controller, 'FollowPathForward')
+        core.prestage_cleared = 'post_1'                                    # now heading for staging itself
+        out = core.tick(Observation(1., (x + nx * 1.5, y + ny * 1.5, yaw)))
+        self.assertEqual(tuple(out.goal), tuple(post['staging']))
+        self.assertEqual(out.controller, 'FollowPathForward')               # 1.5 m out: outside the reverse zone
+        near = core.tick(Observation(2., (x + nx * .6, y + ny * .6, yaw)))
+        self.assertEqual(near.controller, 'FollowPath')                     # inside it: line-up may reverse
+        self.assertLess(POLICY['staging_reverse_zone_m'] - trader.REVERSE_ZONE_MARGIN_M, 1.5)
+        self.assertGreater(POLICY['staging_reverse_zone_m'] - trader.REVERSE_ZONE_MARGIN_M, .6)
+
+
 class Yield(unittest.TestCase):
     def undocking(self):
         post = BY_ID['post_1']
diff --git a/simulation/coppeliasim/runtime/event_match.py b/simulation/coppeliasim/runtime/event_match.py
index 0a47ec2..8a3eeb4 100644
--- a/simulation/coppeliasim/runtime/event_match.py
+++ b/simulation/coppeliasim/runtime/event_match.py
@@ -134,7 +134,7 @@ def main():
         if any(abs(row['v'])>.01 or abs(row['w'])>.01 for row in monitor.commands):raise RuntimeError('Motion commanded before explicit start')
         if any(math.dist((row['x'],row['y']),scenario['start_pose'][:2])>.05 for row in monitor.samples):raise RuntimeError('Car moved before explicit start')
         staged=['staging_goal_checker.'+k for k in ('plugin','stateful','xy_goal_tolerance','yaw_goal_tolerance','trans_stopped_velocity','rot_stopped_velocity')]
-        result['prestart_motion_passed']=True;result['controller_parameters']=monitor.parameter_readback(['goal_checker_plugins']+staged)
+        result['prestart_motion_passed']=True;result['controller_parameters']=monitor.parameter_readback(['goal_checker_plugins']+staged+(['controller_plugins','FollowPathForward.vx_min'] if scenario['role']=='trader' else []))
         if a.forward_only or a.align_deployment or scenario['role']=='trader':
             from rcl_interfaces.srv import GetParameters
             client=monitor.create_client(GetParameters,'/planner_server/get_parameters')
@@ -151,6 +151,7 @@ def main():
             if not a.forward_only and (result['planner_model']!='REEDS_SHEPP' or result['controller_parameters']['FollowPath.vx_min']>=0.):raise RuntimeError('Expected reversible default planner and controller')
         if scenario['role']=='trader':
             actual=result['controller_parameters']
+            if 'FollowPathForward' not in actual['controller_plugins'] or actual['FollowPathForward.vx_min']!=0.:raise RuntimeError('Forward route controller not configured')
             if actual['staging_goal_checker.plugin']!='nav2_controller::StoppedGoalChecker' or actual['staging_goal_checker.stateful'] is not False or actual['staging_goal_checker.xy_goal_tolerance']>.10 or actual['staging_goal_checker.yaw_goal_tolerance']>.06:raise RuntimeError('Stopped staging checker not configured')
         future=monitor.start.call_async(Trigger.Request())
         if not monitor.wait(future.done,5) or not future.result().success:raise RuntimeError('Referee start refused')
```
