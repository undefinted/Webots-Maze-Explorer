"""Only onboard sensors, known geometry and local sign templates are read at runtime.
All simulation stepping is owned by tick(). Referee truth is never opened here.
"""
RULE_ON = True

import csv
import json
import math
import os
import traceback
import time as wall_time
from collections import deque
from pathlib import Path

import numpy as np
from controller import Robot
from grid_observation import grid_observation, confirmed_correction
from grid_map import GridMap, centre, adjacent, inside, HEADINGS, SIDES, DELTAS, PITCH, wrap
from vision import SignReader
from wall_geometry import fit_wall_heading, accepted_range_innovation, terminal_wall_coordinate

ROOT = Path(__file__).resolve().parent


class EndRun(Exception):
    pass


class Explorer:
    def __init__(self):
        os.chdir(ROOT)
        self.cfg = json.loads((ROOT / 'run_config.json').read_text())
        self.rule_on = bool(self.cfg.get('rule_on', RULE_ON))
        self.robot = Robot()
        self.ms = int(self.robot.getBasicTimeStep())
        self.dt = self.ms/1000.
        self.motors = [self.robot.getDevice(f'{side} wheel motor') for side in ('left', 'right')]
        self.encoders = [self.robot.getDevice(f'{side} wheel sensor') for side in ('left', 'right')]
        self.tof = self.robot.getDevice('tof')
        self.gyro = self.robot.getDevice('gyro')
        self.camera = self.robot.getDevice('camera')
        self.ir = [self.robot.getDevice(f'ps{i}') for i in range(8)]
        for device in self.encoders + [self.tof, self.gyro, self.camera] + self.ir:
            if device is None:
                raise RuntimeError('Missing required robot sensor')
            device.enable(self.ms)
        # Vision runs at 10.4 Hz; odometry and safety retain the 32 ms loop.
        self.camera.enable(3*self.ms)
        for motor in self.motors:
            motor.setPosition(float('inf'))
            motor.setVelocity(0.)
        lookup = np.array(self.tof.getLookupTable()).reshape(-1, 3)
        self.tof_raw, self.tof_dist = lookup[:, 1], lookup[:, 0]
        self.map = GridMap()
        self.cell = (0, 0)
        self.x, self.y = centre(self.cell)
        self.theta = 0.
        self.prev_encoder = None
        self.time = 0.
        self.tick_count = 0
        self.ranges = deque(maxlen=5)
        self.disagreement = deque(maxlen=25)
        self.uncertainty = 0.
        self.wall_innovation = 0.
        self.confidence = 1.
        self.pending_check = None
        self.pending_monitor_axis = None
        self.monitor_residuals = [0., 0.]
        self.monitor_times = [-100., -100.]
        self.monitor_votes = [0, 0]
        self.checking = False
        self.last_check = -100.
        self.last_recovery = -100.
        self.recovery_until = 0.
        self.scanned = set()
        self.signs = {}
        self.panels = set()
        self.reader = SignReader(ROOT / 'templates')
        self.explore_end = -1.
        self.goal_time = -1.
        self.cmd_v, self.cmd_w = 0., 0.
        self.ray_anchor = None
        self.anchor_is_mapped = False
        self.move_direction = None
        self.last_heading_alignment = -100.
        self.raw_front = 2.
        self.reason = 'initializing'
        self.files = []
        for name in ('pose_log.csv', 'confidence_log.csv', 'sensor_log.csv', 'recovery_log.csv', 'heading_corrections.csv', 'terminal_recoveries.csv'):
            file = (ROOT / name).open('w', newline='', encoding='utf-8')
            self.files.append(file)
        self.pose, self.events, self.sensors, self.recoveries, self.heading_events, self.terminal_events = [csv.writer(f) for f in self.files]
        self.events.writerow(['time', 'confidence', 'dx', 'dy', 'dheading'])
        self.sensors.writerow(['time', 'tof_m', 'gyro_z_rad_s', 'encoder_yaw_rad',
                               'confidence', 'row', 'col', 'phase'] + [f'ps{i}' for i in range(8)])
        self.recoveries.writerow(['time', 'encoder_gyro_disagreement_rad', 'action'])
        self.heading_events.writerow(['time', 'direction', 'drift_rad', 'plane_residual_m', 'wall_distance_m', 'accepted'])
        self.terminal_events.writerow(['time', 'target_row', 'target_col', 'direction', 'initial_range_m', 'pose_correction_m'])
        self.phase = 'initialization'
        (ROOT / 'signs').mkdir(exist_ok=True)
        (ROOT / 'debug_views').mkdir(exist_ok=True)
        for path in (ROOT / 'debug_views').glob('panel_*'):
            if path.is_file():
                path.unlink()
        for path in (ROOT / 'signs').glob('sign_*.png'):
            path.unlink()
        for name in ('run_status.json', 'failure.txt'):
            (ROOT / name).unlink(missing_ok=True)
        self.grid_request=None;self.grid_votes=0;self.grid_key=None
        self.monitor_request_file=(ROOT/'monitor_requests.csv').open('w',newline='',encoding='utf-8')
        self.monitor_requests=csv.writer(self.monitor_request_file)
        self.monitor_requests.writerow(['decision','confidence','source','direction','plane','residual'])
        self.monitor_action_file=(ROOT/'monitor_actions.csv').open('w',newline='',encoding='utf-8')
        self.monitor_actions=csv.writer(self.monitor_action_file)
        self.monitor_actions.writerow(['decision','action_start','action_end','source','result','correction','spread'])
        self.monitor_cancel_file=(ROOT/'monitor_cancellations.csv').open('w',newline='',encoding='utf-8')
        self.monitor_cancels=csv.writer(self.monitor_cancel_file)
        self.monitor_cancels.writerow(['time','decision','reason'])
        self.files += [self.monitor_request_file,self.monitor_action_file,self.monitor_cancel_file]
        self.snapshot()

    def command(self, velocity=0., omega=0.):
        self.cmd_v, self.cmd_w = velocity, omega
        speeds = [(velocity-omega*.026)/.02, (velocity+omega*.026)/.02]
        maximum = min(m.getMaxVelocity() for m in self.motors)
        scale = max(1., max(abs(s) for s in speeds)/maximum)
        for motor, speed in zip(self.motors, speeds):
            motor.setVelocity(speed/scale)

    def tick(self):
        if self.robot.step(self.ms) == -1:
            raise EndRun('simulation_stopped')
        self.time = self.robot.getTime()
        self.tick_count += 1
        enc = np.array([e.getValue() for e in self.encoders])
        gyro = self.gyro.getValues()[2]/7510.
        encoder_yaw = 0.
        if self.prev_encoder is not None:
            dl, dr = (enc-self.prev_encoder)*.02
            encoder_yaw = (dr-dl)/.052
            dtheta = gyro*self.dt
            distance = (dl+dr)/2
            self.x += distance*math.cos(self.theta+dtheta/2)
            self.y += distance*math.sin(self.theta+dtheta/2)
            self.theta = wrap(self.theta+dtheta)
            self.disagreement.append(abs(encoder_yaw/1.08-dtheta))
            self.uncertainty += abs(distance)*.015 + abs(dtheta)*.001
        self.prev_encoder = enc
        raw = self.tof.getValue()
        distance = float(np.interp(raw, self.tof_raw, self.tof_dist))
        self.raw_front = distance
        self.ranges.append(distance)
        self.front = float(np.median(self.ranges))
        self.ps = [p.getValue() for p in self.ir]
        if self.move_direction is not None and self.ray_anchor is not None:
            direction = self.move_direction
            if abs(wrap(self.theta-HEADINGS[direction])) < .07 and .04 < self.front < 1.5:
                sign = [1, 1, -1, -1][direction]
                measured = self.ray_anchor - sign*(self.front+.034)
                current = self.y if direction % 2 == 0 else self.x
                innovation = measured-current
                self.wall_innovation = abs(innovation)
                if accepted_range_innovation(innovation, self.anchor_is_mapped):
                    if direction % 2 == 0:
                        self.y += .25*innovation
                    else:
                        self.x += .25*innovation
        disagreement = sum(self.disagreement)
        if self.cmd_v > .02 and disagreement > .10 and self.time-self.last_recovery > 3:
            self.last_recovery = self.time
            self.recovery_until = self.time+2.
            self.recoveries.writerow([self.time, disagreement, 'slow_and_gyro_heading_feedback'])
            print(f'[recovery] t={self.time:.2f} disagreement={disagreement:.4f}', flush=True)
        self.motion_confidence = math.exp(-max(0., disagreement-.025)/.16
                                   - self.wall_innovation/.06 - self.uncertainty/.12)
        self.update_monitoring_confidence()
        self.pose.writerow([f'{self.time:.3f}', f'{self.x:.6f}', f'{self.y:.6f}', f'{self.theta:.6f}'])
        self.sensors.writerow([self.time, distance, gyro, encoder_yaw, self.confidence,
                               self.cell[0]+1, self.cell[1]+1, self.phase, *self.ps])
        for file in self.files:
            file.flush()
        if self.time >= self.cfg.get('max_sim_time_s', 5400):
            raise EndRun('time_limit')
        if self.cfg.get('experiment') and max(self.ps) > 1000:
            raise EndRun('ps_above_1000')
        if max(self.ps) > 2400:
            raise EndRun('safety_proximity')
        if len(self.ranges) >= 3 and self.tick_count % 3 == 0:
            self.recognize()

    def _update_mapped_confidence(self):
        # Use an independently mapped wall; departure-relative anchors cannot
        # detect a global longitudinal estimator offset.
        direction = min(range(4), key=lambda d: abs(wrap(HEADINGS[d]-self.theta)))
        plane = self.map.wall_plane(self.cell, direction)
        valid = plane is not None and abs(wrap(HEADINGS[direction]-self.theta)) < .02 and .035 < self.front < 1.2
        axis = direction % 2
        if valid:
            sign = [1, 1, -1, -1][direction]
            measured = plane-sign*(self.front+.034)
            current = self.y if axis == 0 else self.x
            residual = abs(measured-current)
            if self.time-self.monitor_times[axis] > .25:
                self.monitor_votes[axis] = 0
            self.monitor_residuals[axis] = residual
            self.monitor_times[axis] = self.time
            self.monitor_votes[axis] = self.monitor_votes[axis]+1 if residual > -.04*math.log(self.cfg.get('confidence_threshold', .35)) else 0
            if residual < .03 and self.pending_monitor_axis == axis and not self.checking:
                self.pending_check = None
                self.pending_monitor_axis = None
        recent = [r for r,t in zip(self.monitor_residuals,self.monitor_times) if self.time-t <= 3.]
        self.confidence = math.exp(-max(recent)/.04) if recent else .5
        if (self.rule_on and not self.checking and self.pending_check is None
                and self.confidence < self.cfg.get('confidence_threshold', .35)
                and self.time-self.last_check > 15 and valid and self.monitor_votes[axis] >= 3):
            self.pending_check = (self.time, self.confidence)
            self.pending_monitor_axis = axis

    def update_monitoring_confidence(self):
        before=self.pending_check
        self._update_mapped_confidence()
        if before is not None and self.pending_check is None:
            self.monitor_cancels.writerow([self.time,before[0],'fresh_mapped_residual_resolved'])
            self.grid_request=None
        direction=min(range(4),key=lambda d:abs(wrap(HEADINGS[d]-self.theta)))
        observation=grid_observation(self.x,self.y,self.theta,self.front,direction)
        valid=(not self.checking and self.phase=='drive' and self.cmd_v>.02
               and direction==self.move_direction and max(self.ps)<800
               and self.map.wall_plane(self.cell,direction) is None and observation is not None)
        if valid:
            key=observation['key']
            self.grid_votes=self.grid_votes+1 if self.grid_key==key else 1
            self.grid_key=key
            # 35mm leaves a5mm nominal margin above the rubric's30mm limit.
            # No truth is consulted online; this margin must be tested empirically.
            if abs(observation['residual'])<=.035:self.grid_votes=0
            self.confidence=min(self.confidence,math.exp(-abs(observation['residual'])/(.035/-math.log(.35))))
            if (self.rule_on and self.pending_check is None and self.grid_votes>=3
                    and self.time-self.last_check>15):
                self.pending_check=(self.time,self.confidence)
                self.pending_monitor_axis=observation['axis']
                self.grid_request=dict(observation)
                self.monitor_requests.writerow([self.time,self.confidence,'grid',direction,
                    observation['plane'],observation['residual']])
                self.monitor_request_file.flush()
                self.grid_votes=0
        else:
            self.grid_votes=0;self.grid_key=None

    def routine_wall_update(self,*args,**kwargs):
        before=self.pending_check
        self._routine_wall_update(*args,**kwargs)
        if before is not None and self.pending_check is None:
            self.monitor_cancels.writerow([self.time,before[0],'accepted_Task_A_correction'])
            self.monitor_cancel_file.flush();self.grid_request=None

    def active_check(self):
        if self.grid_request is not None:return self.active_grid_check()
        decision=self.pending_check[0];start=self.time
        self._mapped_active_check()
        self.monitor_actions.writerow([decision,start,self.time,'mapped','completed',0,0])
        self.monitor_action_file.flush()

    def active_grid_check(self):
        decision,confidence=self.pending_check;request=self.grid_request
        self.pending_check=None;self.pending_monitor_axis=None;self.grid_request=None
        self.checking=True;start=self.time;before=(self.x,self.y,self.theta)
        phase=self.phase;move=self.move_direction;anchor=self.ray_anchor;mapped=self.anchor_is_mapped
        self.phase='active_grid_check';self.move_direction=None;self.ray_anchor=None
        direction=request['direction'];axis=request['axis'];result='interrupted';spread=-1.;correction=0.
        try:
            self.command();self.settle(6)
            poses=[];ranges=[]
            for offset in (-.04,.04):
                self.turn(direction,offset)  # includes the existing5-sample stopped settling
                for block in range(2):
                    values=[]
                    for _ in range(6):self.tick();values.append(self.raw_front)
                    poses.append((self.x,self.y,self.theta));ranges.append(float(np.median(values)))
            confirmed=confirmed_correction(request['plane'],direction,poses,ranges)
            if confirmed is None:result='association_rejected'
            else:
                correction,spread=confirmed
                if axis==0:self.y+=correction
                else:self.x+=correction
                result='confirmed'
            self.turn(direction)
        finally:
            self.command()
            self.events.writerow([decision,confidence,self.x-before[0],self.y-before[1],wrap(self.theta-before[2])])
            self.files[1].flush()
            self.monitor_actions.writerow([decision,start,self.time,'grid',result,correction,spread])
            self.monitor_action_file.flush()
            print(f'[check_grid] decision={decision:.3f} start={start:.3f} end={self.time:.3f} result={result} correction={correction:.5f}',flush=True)
            self.last_check=self.time;self.grid_votes=0;self.grid_key=None
            self.monitor_residuals[axis]=0.;self.monitor_times[axis]=self.time;self.monitor_votes[axis]=0
            self.checking=False;self.phase=phase;self.move_direction=move
            # A departure-relative anchor must not pull the corrected pose back.
            self.ray_anchor=request['plane'] if result=='confirmed' and move==direction else anchor
            self.anchor_is_mapped=False if result=='confirmed' and move==direction else mapped

    def settle(self, samples=5):
        self.command()
        self.ranges.clear()
        for _ in range(samples):
            self.tick()

    def turn(self, direction, offset=0.):
        target = wrap(HEADINGS[direction]+offset)
        self.move_direction, self.ray_anchor = None, None
        start = self.time
        stable = 0
        while True:
            error = wrap(target-self.theta)
            stable = stable+1 if abs(error) < .012 else 0
            if stable >= 3:
                break
            if self.time-start > 12:
                raise EndRun('turn_timeout')
            omega = max(-2., min(2., 5.*error))
            self.command(0., omega)
            self.tick()
        self.settle()

    def align_wall_heading(self, direction):
        """Routine Task A: observe wall normal independently of gyro integral."""
        previous_phase = self.phase
        self.phase = 'heading_alignment'
        angles, ranges = [], []
        for offset in (-.34, -.17, 0., .17, .34):
            self.turn(direction, offset)
            self.settle(8)
            values, headings = [], []
            for _ in range(32):
                self.tick()
                values.append(self.raw_front)
                headings.append(wrap(self.theta-HEADINGS[direction]))
            angles.append(float(np.mean(headings)))
            ranges.append(float(np.median(values)))
        result = fit_wall_heading(angles, ranges)
        if result is not None:
            correction, residual, distance = result
            self.theta = wrap(self.theta+correction)
            self.heading_events.writerow([self.time, SIDES[direction], correction, residual, distance, 1])
            print(f'[heading] t={self.time:.2f} correction={correction:.4f} residual={residual:.5f}', flush=True)
        else:
            self.heading_events.writerow([self.time, SIDES[direction], 0, -1, -1, 0])
        self.files[4].flush()
        self.last_heading_alignment = self.time
        self.turn(direction)
        self.phase = previous_phase

    def maybe_align_heading(self):
        if self.time-self.last_heading_alignment < 70:
            return
        candidates = [d for d in range(4) if self.map.wall(self.cell, d) == 1]
        saved = min(range(4), key=lambda d: abs(wrap(HEADINGS[d]-self.theta)))
        for direction in sorted(candidates, key=lambda d: abs(wrap(HEADINGS[d]-self.theta))):
            self.turn(direction)
            if .055 < self.front < .16:
                self.align_wall_heading(direction)
                break
        self.turn(saved)

    def _routine_wall_update(self, direction, maximum_range=.18, maximum_correction=.08):
        if not (.035 < self.front < maximum_range):
            return
        plane = self.map.wall_plane(self.cell, direction)
        if plane is None:
            return
        sign = [1, 1, -1, -1][direction]
        measured = plane-sign*(self.front+.034)
        current = self.y if direction % 2 == 0 else self.x
        correction = measured-current
        if abs(correction) < maximum_correction:
            if direction % 2 == 0:
                self.y = measured
            else:
                self.x = measured
            self.uncertainty *= .6
            self.wall_innovation = 0.
            axis = direction % 2
            self.monitor_residuals[axis] = 0.
            self.monitor_times[axis] = self.time
            self.monitor_votes[axis] = 0
            if self.pending_monitor_axis == axis and not self.checking:
                self.pending_check = None
                self.pending_monitor_axis = None

    def scan_cell(self):
        self.phase = 'scan'
        remaining = list(range(4))
        while remaining:
            direction = min(remaining, key=lambda d: abs(wrap(HEADINGS[d]-self.theta)))
            remaining.remove(direction)
            self.turn(direction)
            if .055 < self.front < .16 and self.time-self.last_heading_alignment >= 70:
                self.align_wall_heading(direction)
            wall = self.front < .18
            self.map.observe(self.cell, direction, wall)
            self.routine_wall_update(direction)
            for _ in range(3):
                self.tick()
        self.scanned.add(self.cell)
        for direction in list(self.panels):
            if (self.map.wall(self.cell, direction) == 1 and self.map.wall(self.cell, (direction+2) % 4) == 0
                    and adjacent(self.cell, (direction+2) % 4) != (14, 14)):
                self.view_panel(direction)
        self.panels.clear()
        self.snapshot()

    def view_panel(self, direction):
        """Back up inside an observed open corridor to obtain an unclipped image."""
        self.phase = 'sign_view'
        self.turn(direction)
        self.move_direction = direction
        self.ray_anchor = self.map.wall_plane(self.cell, direction)
        self.anchor_is_mapped = self.ray_anchor is not None
        start = self.time
        while self.front < .19 and self.time-start < 5:
            if max(self.ps[3:5]) > 800:
                break
            error = wrap(HEADINGS[direction]-self.theta)
            self.command(-.035, max(-.5, min(.5, 5*error)))
            self.tick()
        self.settle(12)
        debug_name = f'debug_views/panel_{self.cell[0]+1}_{self.cell[1]+1}_{SIDES[direction]}'
        self.camera.saveImage(debug_name+'.png', 100)
        (ROOT / (debug_name+'.json')).write_text(json.dumps({
            'time': self.time, 'tof_m': self.front,
            'pose': [self.x, self.y, self.theta],
            'reader': getattr(self.reader, 'last_debug', {})}, indent=2), encoding='utf-8')
        # Return using measured wall range, rather than replaying wheel rotations.
        start = self.time
        while self.front > .084 and self.time-start < 6:
            error = wrap(HEADINGS[direction]-self.theta)
            self.command(min(.035, max(.01, (self.front-.081)*1.5)), max(-.5, min(.5, 5*error)))
            self.tick()
        self.command()
        self.move_direction, self.ray_anchor = None, None
        self.settle()
        self.routine_wall_update(direction)

    def _mapped_active_check(self):
        decision, confidence = self.pending_check
        self.pending_check = None
        self.checking = True
        self.phase = 'active_check'
        before = (self.x, self.y, self.theta)
        saved_direction = min(range(4), key=lambda d: abs(wrap(HEADINGS[d]-self.theta)))
        observed = 0
        measured_axes = set()
        candidates = [d for d in range(4) if self.map.wall_plane(self.cell, d) is not None]
        for direction in sorted(candidates, key=lambda d: self.map.wall(self.cell, d) != 1):
            if direction % 2 in measured_axes and any(d % 2 not in measured_axes for d in candidates):
                continue
            self.turn(direction)
            self.settle(12)
            if self.front < 1.2:
                self.routine_wall_update(direction, maximum_range=1.2, maximum_correction=.23)
                observed += 1
                measured_axes.add(direction % 2)
            if observed >= 2:
                break
        self.turn(saved_direction)
        self.events.writerow([decision, confidence, self.x-before[0], self.y-before[1], wrap(self.theta-before[2])])
        self.files[1].flush()
        self.last_check = self.time
        self.uncertainty *= .5
        self.wall_innovation = 0.
        self.disagreement.clear()
        self.checking = False
        print(f'[check] decision={decision:.3f} confidence={confidence:.3f} walls={observed} correction=({self.x-before[0]:.4f},{self.y-before[1]:.4f})', flush=True)

    def drive(self, destination):
        self.maybe_align_heading()
        if self.pending_check is not None and not self.checking:
            self.active_check()
        dr, dc = destination[0]-self.cell[0], destination[1]-self.cell[1]
        direction = DELTAS.index((dr, dc))
        self.phase = 'turn'
        self.turn(direction)
        if self.map.wall(self.cell, direction) != 0:
            raise EndRun('planned_edge_not_open')
        target_x, target_y = centre(destination)
        start = self.time
        self.move_direction = direction
        sign = [1, 1, -1, -1][direction]
        axis = self.y if direction % 2 == 0 else self.x
        plane = self.map.wall_plane(self.cell, direction)
        self.ray_anchor = plane if plane is not None else axis+sign*(self.front+.034)
        self.anchor_is_mapped = plane is not None
        if self.front > 1.5 and plane is None:
            self.ray_anchor = None
        self.phase = 'drive'
        while True:
            ex, ey = target_x-self.x, target_y-self.y
            along = ex*math.cos(HEADINGS[direction])+ey*math.sin(HEADINGS[direction])
            # The goal's east/south boundary is known. Verify physical entry by
            # its measured range rather than trusting an accumulated pose error.
            if (destination == (14, 14) and self.front < .12) or (destination != (14, 14) and along <= .0035):
                break
            if self.time-start > 14:
                raise EndRun('drive_timeout')
            remaining = max(along, self.front-.10) if destination == (14, 14) else along
            if destination == (14, 14):
                cross_track = -ex*math.sin(HEADINGS[direction])+ey*math.cos(HEADINGS[direction])
                desired = HEADINGS[direction]+math.atan2(cross_track, max(.10, remaining))
            else:
                desired = math.atan2(ey, ex)
            error = wrap(desired-self.theta)
            velocity = min(self.cfg.get('cruise_speed_m_s', .075), max(.012, remaining*1.8))
            if self.time < self.recovery_until:
                velocity = min(velocity, .025)
            if abs(error) > .25:
                velocity = 0.  # restore heading before accumulating lateral travel
            if self.front < .035:
                current = self.y if direction % 2 == 0 else self.x
                target = target_y if direction % 2 == 0 else target_x
                association = terminal_wall_coordinate(target, current, sign, self.front,
                                                        self.map.wall(destination, direction))
                if association is None or abs(wrap(self.theta-HEADINGS[direction])) > .07:
                    raise EndRun('unexpected_front_obstacle')
                self.command()
                measured, wall_plane = association
                self.map.observe(destination, direction, True)
                self.terminal_events.writerow([self.time, destination[0]+1, destination[1]+1,
                                              SIDES[direction], self.front, measured-current])
                self.files[5].flush()
                if direction % 2 == 0:
                    self.y = measured
                else:
                    self.x = measured
                self.ray_anchor, self.anchor_is_mapped = wall_plane, True
                retreat_start = self.time
                self.phase = 'terminal_recovery'
                # The rear edge is the already traversed entry from self.cell.
                # Back away using measured range, rather than encoder distance.
                while self.front < .079:
                    if self.time-retreat_start > 6:
                        raise EndRun('terminal_recovery_timeout')
                    yaw_error = wrap(HEADINGS[direction]-self.theta)
                    self.command(-.025, max(-.5, min(.5, 5*yaw_error)))
                    self.tick()
                self.command()
                self.settle()
                self.phase = 'drive'
                print(f'[terminal_recovery] t={self.time:.2f} target=({destination[0]+1},{destination[1]+1})', flush=True)
                continue
            omega = max(-1.5, min(1.5, 6.*error))
            self.command(velocity, omega)
            self.tick()
            if self.pending_check is not None and self.grid_request is not None and not self.checking:
                check_start=self.time
                self.active_check()
                start+=self.time-check_start  # global experiment/run limits still apply every tick

        self.command()
        self.move_direction, self.ray_anchor = None, None
        self.settle()
        self.cell = destination
        self.map.visited.add(destination)
        if self.map.wall(self.cell, direction) == 1:
            self.routine_wall_update(direction)
        if destination == (14, 14):
            self.goal_time = self.time
            self.snapshot()
            raise EndRun('goal_reached')
        self.snapshot()
        if len(self.map.visited) % 10 == 0:
            print(f'[progress] t={self.time:.1f} cell=({destination[0]+1},{destination[1]+1}) visited={len(self.map.visited)} signs={len(self.signs)} confidence={self.confidence:.3f}', flush=True)

    def recognize(self):
        direction = min(range(4), key=lambda d: abs(wrap(self.theta-HEADINGS[d])))
        if abs(wrap(self.theta-HEADINGS[direction])) > .08 or self.cmd_v < -.001:
            return
        result = self.reader.detect(self.camera.getImage(), self.camera.getWidth(), self.camera.getHeight())
        if self.phase == 'scan' and self.reader.blue_visible and self.front < .18:
            self.panels.add(direction)
        if result is None:
            return
        number, score = result
        if number in self.signs and self.signs[number][0] >= score:
            return
        sign = [1, 1, -1, -1][direction]
        row = round(-self.y/PITCH-.5)
        col = round(self.x/PITCH-.5)
        if direction % 2:
            boundary = round((self.x+sign*(self.front+.034))/PITCH)
            col = boundary-1 if direction == 1 else boundary
        else:
            boundary = round(-(self.y+sign*(self.front+.034))/PITCH)
            row = boundary if direction == 0 else boundary-1
        if not inside((row, col)):
            return
        self.signs[number] = (score, row+1, col+1, SIDES[direction], self.time)
        self.camera.saveImage(f'signs/sign_{number}.png', 100)
        print(f'[sign] number={number} score={score:.3f} cell=({row+1},{col+1}) side={SIDES[direction]} t={self.time:.2f}', flush=True)

    def atomic_csv(self, name, rows):
        temporary = ROOT / (name+'.tmp')
        with temporary.open('w', newline='', encoding='utf-8') as file:
            csv.writer(file).writerows(rows)
        # Windows readers and antivirus can briefly deny FILE_SHARE_DELETE.
        # Retain the previous complete snapshot until replacement succeeds.
        for attempt in range(20):
            try:
                temporary.replace(ROOT / name)
                break
            except PermissionError:
                if attempt == 19:
                    raise
                wall_time.sleep(.01)

    def snapshot(self):
        self.atomic_csv('wallmap.csv', self.map.codes())
        self.atomic_csv('signs_found.csv', [['number', 'score', 'row', 'col', 'side', 'time']]
                        + [[n, *self.signs[n]] for n in sorted(self.signs)])
        end = self.explore_end
        self.atomic_csv('exploration_times.csv', [
            ['explore_start_s', 'explore_end_s', 'explore_duration_s', 'goal_reached_s', 'cells_visited', 'signs_found'],
            [0, end, end if end >= 0 else -1, self.goal_time, len(self.map.visited), len(self.signs)]])

    def execute(self):
        self.settle(20)
        self.map.visited.add(self.cell)
        print(f'[start] rule_on={self.rule_on} timestep={self.ms} camera={self.camera.getWidth()}x{self.camera.getHeight()}', flush=True)
        if self.cfg.get('mode') == 'calibration':
            self.calibrate()
            return
        while True:
            if self.cell not in self.scanned:
                self.scan_cell()
            if self.pending_check is not None:
                self.active_check()
            route = self.map.shortest(self.cell, explore=True)
            if route is None:
                self.explore_end = self.time
                route = self.map.shortest(self.cell, target=(14, 14))
                if route is None:
                    raise EndRun('goal_unreachable_in_observed_map')
                print(f'[goal_path] cells={len(route)} explored={len(self.map.visited)} time={self.time:.2f}', flush=True)
                self.snapshot()
                for index, cell in enumerate(route, 1):
                    self.drive(cell)
                    # Routine Task A wall constraints remain necessary on revisits.
                    # Use the same schedule with RULE_ON enabled and disabled.
                    if index % 4 == 0:
                        self.scan_cell()
                raise EndRun('goal_path_empty')
            self.drive(route[0])

    def calibrate(self):
        records = []
        for direction in [0, 1, 2, 3, 1]:
            before = self.time
            self.turn(direction)
            records.append([self.time, 'turn', SIDES[direction], self.x, self.y, self.theta, self.time-before])
        self.scan_cell()
        for direction in [1, 2]:
            if self.map.wall(self.cell, direction) == 0:
                destination = adjacent(self.cell, direction)
                self.drive(destination)
                records.append([self.time, 'forward_0.25m', SIDES[direction], self.x, self.y, self.theta, 0])
                break
        self.atomic_csv('calibration.csv', [['time', 'action', 'direction', 'x', 'y', 'heading', 'duration'], *records])
        raise EndRun('calibration_complete')

    def finish(self, reason):
        self.command()
        self.reason = reason
        self.snapshot()
        for file in self.files:
            file.flush()
            file.close()
        status = {'stop_reason': reason, 'stop_time_s': self.time,
                  'cells_visited': len(self.map.visited), 'signs_found': len(self.signs),
                  'goal_reached_s': self.goal_time, 'rule_on': self.rule_on,
                  'phase': self.phase, 'cell': [self.cell[0]+1, self.cell[1]+1],
                  'estimated_pose': [self.x, self.y, self.theta]}
        (ROOT / 'run_status.tmp').write_text(json.dumps(status, indent=2), encoding='utf-8')
        (ROOT / 'run_status.tmp').replace(ROOT / 'run_status.json')
        print('[stop] ' + json.dumps(status), flush=True)


if __name__ == '__main__':
    explorer = None
    try:
        explorer = Explorer()
        explorer.execute()
    except EndRun as event:
        if explorer:
            explorer.finish(str(event))
    except Exception:
        (ROOT / 'failure.txt').write_text(traceback.format_exc(), encoding='utf-8')
        if explorer:
            explorer.finish('controller_exception')
        raise
