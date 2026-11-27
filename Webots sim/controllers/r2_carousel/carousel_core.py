"""
carousel_core.py -- what the carousel R2 decides, tick by tick.
================================================================

No Webots import. The simulator (carousel_io.WebotsCarouselIO) and the
headless tests (test_carousel.FakeIO) both drive this same class, so what the
tests pass is what Webots runs.

THE WHOLE MACHINE IN FOUR SENTENCES
  1. A strip that falls into the funnel is captured and waits in the neck.
  2. R2 turns ITS ORDER's compartment under the funnel and lets it drop in.
  3. When the order is complete it is STAGED, and R2 asks for R3.
  4. When R3 is docked, R2 turns that compartment over the hole, opens the
     shutter, and the strips slide down the discharge chute into R3's box.

One job at a time, so the rotor can never be asked to be in two places:

    FILL k       turn compartment k under the funnel, drop the neck strips
    DISCHARGE k  turn compartment k over the hole, open, slide, close, hand over

A FILL always wins over a DISCHARGE that has not started, because a strip in
the neck is R1 waiting. A job that has started always finishes.

WHO DECIDES WHAT (the `brain`)
  The station moves things; it does not know where orders come from. The
  brain answers five questions, and each level supplies its own:

    identify(strip_name)             -> order id, or None (ask again later)
    order_complete(order, names)     -> may this compartment be staged?
    discharge_allowed(order)         -> is R3 docked and lined up?
    on_staged(order, k)              -> ask for R3
    on_loaded(order, names)          -> tell R3 to go

  Level 3's brain is a list of test strips; level 5's is R1's database.
"""

import math

import carousel_config as C
import carousel_geometry as G

# strip states, in the order a strip passes through them
FUNNEL, NECK, DROPPING, STORED, DISCHARGING, IN_CONTAINER, HANDED = (
    "FUNNEL", "NECK", "DROPPING", "STORED", "DISCHARGING", "IN_CONTAINER",
    "HANDED")

# compartment states
FREE, FILLING, STAGED, EMPTYING = "FREE", "FILLING", "STAGED", "EMPTYING"


class Strip:
    def __init__(self, name, handle, size, pos, quat, t):
        self.name = name
        self.handle = handle
        self.size = size                   # (length, width, thickness)
        self.pos = pos                     # station frame
        self.quat = quat                   # station frame (w, x, y, z)
        self.state = FUNNEL
        self.order = None
        self.comp = None
        self.slot_y = None                 # centre height in its compartment
        self.path = []                     # [(pos, quat, speed)]
        self.delay = 0.0                   # s to wait before moving
        self.t_capture = t
        self.t_neck = None
        self.t_last_ask = -1e9

    @property
    def thickness(self):
        return self.size[2]


class Compartment:
    def __init__(self, k):
        self.k = k
        self.order = None
        self.strips = []                   # in stacking order
        self.top = 0.0                     # stack height above the plate
        self.state = FREE

    def label(self):
        return "C%d" % (self.k + 1)


class Carousel:
    def __init__(self, io, brain, verbose=True):
        self.io = io
        self.brain = brain
        self.verbose = verbose
        self.comps = [Compartment(k) for k in range(C.N_COMPARTMENTS)]
        self.strips = {}                   # name -> Strip
        self.job = None                    # dict, see _start_*
        self.rotor_goal = 0.0
        self.shutter_goal = C.SHUTTER_CLOSED
        self._rotor_last = None
        self._last_complete_check = -1e9
        self._last_prepos = None
        self.events = []                   # (t, text) -- what tests read
        self.faults = []
        io.command_rotor(0.0)
        io.command_shutter(C.SHUTTER_CLOSED)

    # ── reporting ─────────────────────────────────────────────────────
    def say(self, text):
        t = self.io.now()
        self.events.append((t, text))
        if self.verbose:
            print("[R2] t=%6.2f  %s" % (t, text), flush=True)

    def fault(self, text):
        self.faults.append((self.io.now(), text))
        self.say("FAULT: " + text)

    def summary(self):
        rotor = self.io.rotor_angle()
        under = G.compartment_at(C.FILL_ANGLE, rotor)
        parts = []
        for c in self.comps:
            if c.order is None and not c.strips:
                parts.append("%s:-" % c.label())
            else:
                parts.append("%s:%s(%d)%s" % (c.label(), c.order, len(c.strips),
                                              "" if c.state == FILLING
                                              else "/" + c.state))
        neck = [s.name for s in self.strips.values() if s.state == NECK]
        return ("rotor=%+7.1fdeg (C%d under funnel)  shutter=%s  job=%s | %s"
                " | neck=%s" % (math.degrees(rotor), under + 1,
                                "OPEN" if self.io.shutter_angle() > 0.5
                                else "closed",
                                self.job["kind"] + " " + self.comps[
                                    self.job["k"]].label() if self.job
                                else "-", "  ".join(parts),
                                ",".join(neck) or "-"))

    # ── the tick ──────────────────────────────────────────────────────
    def tick(self):
        now = self.io.now()
        dt = self.io.dt()
        self._capture(now)
        self._animate(dt)
        self._ride_rotor()
        self._identify(now)
        self._check_complete(now)
        self._run_job(now)
        if self.job is None:
            self._schedule(now)

    # ── 1. capture ────────────────────────────────────────────────────
    def _capture(self, now):
        for name, handle, pos, quat, size in self.io.new_strips_in_funnel():
            if name in self.strips:
                continue
            self.io.take(handle)
            s = Strip(name, handle, size, pos, quat, now)
            waiting = sum(1 for x in self.strips.values()
                          if x.state in (FUNNEL, NECK))
            s.path = [(self._neck_point(waiting),
                       G.q_from_m(G.strip_flat_m_station(C.FILL_ANGLE)),
                       C.FUNNEL_SPEED)]
            self.strips[name] = s
            r = math.hypot(pos[0] - C.FUNNEL_X, pos[2] - C.FUNNEL_Z)
            self.say("captured %s  %.0f mm off the funnel axis, y=%.3f"
                     % (name, r * 1000, pos[1]))

    @staticmethod
    def _neck_point(queue_pos):
        x, y, z = G.neck_hold()
        return (x, y + 0.012 * queue_pos, z)

    # ── 2. animation ──────────────────────────────────────────────────
    def _animate(self, dt):
        for s in self.strips.values():
            if not s.path:
                continue
            if s.delay > 0.0:
                s.delay -= dt
                continue
            target, quat, speed = s.path[0]
            d = G.v_sub(target, s.pos)
            dist = G.v_norm(d)
            step = speed * dt
            if dist <= step or dist < 1e-9:
                s.pos, s.quat = target, quat
                s.path.pop(0)
                if not s.path:
                    self._arrived(s)
            else:
                frac = step / dist
                s.pos = G.v_add(s.pos, G.v_scale(d, frac))
                s.quat = G.q_slerp(s.quat, quat, frac)
            self.io.set_strip_pose(s.handle, s.pos, s.quat)

    def _arrived(self, s):
        now = self.io.now()
        if s.state == FUNNEL:
            s.state = NECK
            s.t_neck = now
        elif s.state == DROPPING:
            s.state = STORED
            self.say("%s is in %s (%s), stack %d"
                     % (s.name, self.comps[s.comp].label(), s.order,
                        len(self.comps[s.comp].strips)))
        elif s.state == DISCHARGING:
            s.state = IN_CONTAINER

    # ── 3. strips in compartments ride the rotor ──────────────────────
    def _ride_rotor(self):
        rotor = self.io.rotor_angle()
        if self._rotor_last is not None and abs(rotor - self._rotor_last) < 1e-6:
            return
        self._rotor_last = rotor
        for s in self.strips.values():
            if s.state != STORED:
                continue
            a = G.compartment_angle(s.comp, rotor)
            s.pos = G.compartment_slot(s.comp, rotor, s.slot_y)
            s.quat = G.q_from_m(G.strip_flat_m_station(a))
            self.io.set_strip_pose(s.handle, s.pos, s.quat)

    # ── 4. which order is this strip? ─────────────────────────────────
    def _identify(self, now):
        for s in self.strips.values():
            if s.order is not None or s.state not in (FUNNEL, NECK):
                continue
            if now - s.t_last_ask < 0.25:
                continue
            s.t_last_ask = now
            s.order = self.brain.identify(s.name)
            if s.order is not None:
                self.say("%s belongs to %s" % (s.name, s.order))
            elif s.state == NECK and now - s.t_neck > C.NECK_WAIT_WARN and \
                    now - getattr(s, "t_warned", -1e9) > C.NECK_WAIT_WARN:
                s.t_warned = now
                self.say("%s waiting in the neck %.0f s: nobody has said which "
                         "order it is" % (s.name, now - s.t_neck))

    # ── 5. is an order complete? ──────────────────────────────────────
    def _check_complete(self, now):
        if now - self._last_complete_check < 0.25:
            return
        self._last_complete_check = now
        for c in self.comps:
            if c.state != FILLING or c.order is None:
                continue
            if any(s.state in (FUNNEL, NECK, DROPPING) and s.order == c.order
                   for s in self.strips.values()):
                continue
            names = [s.name for s in c.strips]
            if self.brain.order_complete(c.order, names):
                c.state = STAGED
                self.say("%s STAGED in %s: %s" % (c.order, c.label(),
                                                  ", ".join(names)))
                self.brain.on_staged(c.order, c.k)

    # ── 6. choosing the next job ──────────────────────────────────────
    def _compartment_for(self, order):
        for c in self.comps:
            if c.order == order and c.state in (FILLING, STAGED):
                return c
        rotor = self.io.rotor_angle()
        free = [c for c in self.comps if c.state == FREE]
        if not free:
            return None
        # nearest free compartment to the funnel: least turning
        c = min(free, key=lambda c: abs(G.rotor_for_fill(c.k, rotor) - rotor))
        c.order = order
        c.state = FILLING
        c.strips, c.top = [], 0.0
        self.say("%s assigned to %s" % (order, c.label()))
        return c

    def _schedule(self, now):
        waiting = sorted((s for s in self.strips.values()
                          if s.state == NECK and s.order is not None),
                         key=lambda s: s.t_neck)
        if waiting:
            c = self._compartment_for(waiting[0].order)
            if c is None:
                if int(now * 4) % 20 == 0:
                    self.say("carousel FULL: %s waits in the neck"
                             % waiting[0].name)
                return
            if c.state == STAGED:
                # a late strip for an order already staged: put it in anyway
                c.state = FILLING
            self._start_fill(c.k)
            return
        for c in self.comps:
            if c.state == STAGED and self.brain.discharge_allowed(c.order):
                self._start_discharge(c.k)
                return
        # nothing to do: park the compartment R1 is about to need under the
        # funnel, so its first strip does not wait for the rotor
        nxt = self.brain.upcoming_order()
        if nxt and nxt != self._last_prepos and not any(
                s.state in (FUNNEL, NECK, DROPPING)
                for s in self.strips.values()):
            c = self._compartment_for(nxt)
            if c is not None:
                self._last_prepos = nxt
                self._start_fill(c.k, preposition=True)

    # ── 7. jobs ───────────────────────────────────────────────────────
    def _start_fill(self, k, preposition=False):
        rotor = self.io.rotor_angle()
        self.rotor_goal = G.rotor_for_fill(k, rotor)
        self.io.command_rotor(self.rotor_goal)
        self.job = {"kind": "FILL", "k": k, "phase": "MOVE", "t": self.io.now(),
                    "pre": preposition}
        if abs(self.rotor_goal - rotor) > C.ROTOR_TOL:
            self.say("turning %s under the funnel (%+.0f deg)"
                     % (self.comps[k].label(),
                        math.degrees(self.rotor_goal - rotor)))

    def _start_discharge(self, k):
        rotor = self.io.rotor_angle()
        self.rotor_goal = G.rotor_for_discharge(k, rotor)
        self.io.command_rotor(self.rotor_goal)
        self.comps[k].state = EMPTYING
        self.job = {"kind": "DISCHARGE", "k": k, "phase": "MOVE",
                    "t": self.io.now()}
        self.say("DISCHARGE %s (%s): turning it over the hole (%+.0f deg)"
                 % (self.comps[k].label(), self.comps[k].order,
                    math.degrees(self.rotor_goal - rotor)))

    def _rotor_arrived(self, now, job):
        if abs(self.io.rotor_angle() - self.rotor_goal) > C.ROTOR_TOL:
            job["t"] = now
            if now - job.get("t0", now) > 10.0:
                self.fault("rotor did not reach %.1f deg" %
                           math.degrees(self.rotor_goal))
            return False
        return now - job["t"] >= C.ROTOR_SETTLE

    def _run_job(self, now):
        job = self.job
        if job is None:
            return
        job.setdefault("t0", now)
        if job["kind"] == "FILL":
            self._run_fill(now, job)
        else:
            self._run_discharge(now, job)

    def _run_fill(self, now, job):
        c = self.comps[job["k"]]
        if job["phase"] == "MOVE":
            if not self._rotor_arrived(now, job):
                return
            job["phase"] = "DROP"
            rotor = self.io.rotor_angle()
            drop = [s for s in sorted(self.strips.values(),
                                      key=lambda s: s.t_neck or 0.0)
                    if s.state == NECK and s.order == c.order]
            for s in drop:
                if c.top + s.thickness > C.MAX_STACK_H:
                    self.fault("%s is full; %s stays in the neck"
                               % (c.label(), s.name))
                    continue
                s.comp = c.k
                s.slot_y = C.PLATE_TOP_Y + c.top + s.thickness / 2.0 + 0.0005
                c.top += s.thickness + C.STACK_GAP
                c.strips.append(s)
                s.state = DROPPING
                a = G.compartment_angle(c.k, rotor)
                s.path = [(G.compartment_slot(c.k, rotor, s.slot_y),
                           G.q_from_m(G.strip_flat_m_station(a)),
                           C.DROP_SPEED)]
            if drop:
                self.say("dropping %s into %s"
                         % (", ".join(s.name for s in drop), c.label()))
            return
        if job["phase"] == "DROP":
            if any(s.state == DROPPING for s in self.strips.values()):
                return
            self.job = None

    def _run_discharge(self, now, job):
        c = self.comps[job["k"]]
        ph = job["phase"]
        if ph == "MOVE":
            if not self._rotor_arrived(now, job):
                return
            if not self.brain.discharge_allowed(c.order):
                # R3 moved off the dock while the rotor turned: stop here,
                # stay STAGED, try again when it is back
                c.state = STAGED
                self.say("R3 is no longer lined up: holding %s" % c.order)
                self.job = None
                return
            self.shutter_goal = C.SHUTTER_OPEN
            self.io.command_shutter(self.shutter_goal)
            job["phase"], job["t"] = "OPEN", now
            self.say("shutter OPEN under %s" % c.label())
            return
        if ph == "OPEN":
            if abs(self.io.shutter_angle() - C.SHUTTER_OPEN) > C.SHUTTER_TOL:
                if now - job["t"] > 3.0:
                    self.fault("shutter did not open")
                return
            where = self.io.container_station()
            if where is None:
                self.fault("no container to discharge into")
                self.job = None
                return
            floor, heading = where
            heights, _ = G.stack_heights([s.thickness for s in c.strips])
            slope_q = G.q_from_m(G.strip_on_slope_m_station(G.SLOPE))
            flat_q = G.q_from_m(G.strip_flat_m_station(heading))
            for i, s in enumerate(c.strips):
                x = s.pos[0]
                s.state = DISCHARGING
                s.delay = i * C.DISCHARGE_STAGGER
                # slide until the strip's centre is at the lip, then tip in
                lip = G.chute_rest(C.CHUTE_EXIT_X - 0.010, s.thickness)
                s.path = [
                    (G.chute_rest(x, s.thickness), slope_q, C.FALL_SPEED),
                    (lip, slope_q, C.CHUTE_SPEED),
                    (G.v_add(floor, (0.0, heights[i] + 0.0005, 0.0)), flat_q,
                     C.FALL_SPEED),
                ]
            job["phase"], job["t"] = "SLIDE", now
            self.say("%d strip(s) sliding down the discharge chute"
                     % len(c.strips))
            return
        if ph == "SLIDE":
            if any(s.state == DISCHARGING for s in c.strips):
                return
            self.shutter_goal = C.SHUTTER_CLOSED
            self.io.command_shutter(self.shutter_goal)
            job["phase"], job["t"] = "CLOSE", now
            return
        if ph == "CLOSE":
            if abs(self.io.shutter_angle() - C.SHUTTER_CLOSED) > C.SHUTTER_TOL:
                if now - job["t"] > 3.0:
                    self.fault("shutter did not close")
                return
            names = [s.name for s in c.strips]
            self.io.hand_over([s.handle for s in c.strips],
                              [s.pos for s in c.strips],
                              [s.quat for s in c.strips])
            for s in c.strips:
                s.state = HANDED
            order = c.order
            self.say("shutter closed; %s handed over: %s"
                     % (order, ", ".join(names)))
            c.order, c.strips, c.top, c.state = None, [], 0.0, FREE
            self.job = None
            self.brain.on_loaded(order, names)

    # ── queries for tests and the console ─────────────────────────────
    def strips_in(self, k):
        return [s.name for s in self.comps[k].strips]

    def state_of(self, name):
        s = self.strips.get(name)
        return None if s is None else s.state
