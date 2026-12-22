# Helper code for implementing homing operations
#
# Copyright (C) 2016-2026  Kevin O'Connor <kevin@koconnor.net>
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import logging, math

HOMING_START_DELAY = 0.001
ENDSTOP_SAMPLE_TIME = .000015
ENDSTOP_SAMPLE_COUNT = 4

class ProbeSafetyError(Exception):
    """A probe move stopped on its auxiliary safety endstop."""

# Return a completion that completes when all completions in a list complete
def multi_complete(printer, completions):
    if len(completions) == 1:
        return completions[0]
    # Build completion that waits for all completions
    reactor = printer.get_reactor()
    cp = reactor.register_callback(lambda e: [c.wait() for c in completions])
    # If any completion indicates an error, then exit main completion early
    for c in completions:
        reactor.register_callback(
            lambda e, c=c: cp.complete(1) if c.wait() else 0)
    return cp

# Return a completion that completes when any completion in a list completes
def multi_complete_any(printer, completions):
    if len(completions) == 1:
        return completions[0]
    reactor = printer.get_reactor()
    cp = reactor.register_callback(lambda e: 0)
    for c in completions:
        reactor.register_callback(
            lambda e, c=c: cp.complete(1) if c.wait() else 0)
    return cp

# Tracking of stepper positions during a homing/probing move
class StepperPosition:
    def __init__(self, stepper, endstop_name):
        self.stepper = stepper
        self.endstop_name = endstop_name
        self.stepper_name = stepper.get_name()
        self.start_pos = stepper.get_mcu_position()
        self.start_cmd_pos = stepper.mcu_to_commanded_position(self.start_pos)
        self.halt_pos = self.trig_pos = None
    def note_home_end(self, trigger_time):
        self.halt_pos = self.stepper.get_mcu_position()
        self.trig_pos = self.stepper.get_past_mcu_position(trigger_time)
    def verify_no_probe_skew(self, haltpos):
        new_start_pos = self.stepper.get_mcu_position(self.start_cmd_pos)
        if new_start_pos != self.start_pos:
            logging.warning(
                "Stepper '%s' position skew after probe: pos %d now %d",
                self.stepper.get_name(), self.start_pos, new_start_pos)

# Implementation of homing/probing moves
class HomingMove:
    def __init__(self, printer, endstops, toolhead=None,
                 stepper_endstop=None, shared_endstop_dispatch=False):
        self.printer = printer
        self.endstops = [es for es in endstops if es[0].get_steppers()]
        if toolhead is None:
            toolhead = printer.lookup_object('toolhead')
        self.toolhead = toolhead
        self.stepper_endstop = stepper_endstop
        self.shared_endstop_dispatch = shared_endstop_dispatch
        self.stepper_positions = []
        self.trigger_times = {}
    def get_mcu_endstops(self):
        return [es for es, name in self.endstops]
    def _calc_endstop_rate(self, mcu_endstop, movepos, speed):
        startpos = self.toolhead.get_position()
        axes_d = [mp - sp for mp, sp in zip(movepos, startpos)]
        move_d = math.sqrt(sum([d*d for d in axes_d[:3]]))
        move_t = move_d / speed
        max_steps = max([(abs(s.calc_position_from_coord(startpos)
                              - s.calc_position_from_coord(movepos))
                          / s.get_step_dist())
                         for s in mcu_endstop.get_steppers()])
        if max_steps <= 0.:
            return .001
        return move_t / max_steps
    def calc_toolhead_pos(self, kin_spos, offsets):
        kin_spos = dict(kin_spos)
        kin = self.toolhead.get_kinematics()
        for stepper in kin.get_steppers():
            sname = stepper.get_name()
            kin_spos[sname] += offsets.get(sname, 0) * stepper.get_step_dist()
        thpos = self.toolhead.get_position()
        cpos = kin.calc_position(kin_spos)
        return [cp if cp is not None else tp
                for cp, tp in zip(cpos, thpos[:3])] + thpos[3:]
    def homing_move(self, movepos, speed, probe_pos=False,
                    triggered=True, check_triggered=True):
        # Notify start of homing/probing move
        self.printer.send_event("homing:homing_move_begin", self)
        # Note start location
        self.toolhead.flush_step_generation()
        kin = self.toolhead.get_kinematics()
        kin_spos = {s.get_name(): s.get_commanded_position()
                    for s in kin.get_steppers()}
        stepper_endstops = self.endstops
        if self.stepper_endstop is not None:
            stepper_endstops = [es for es in self.endstops
                                if es[1] == self.stepper_endstop]
        self.stepper_positions = [ StepperPosition(s, name)
                                   for es, name in stepper_endstops
                                   for s in es.get_steppers() ]
        # Start endstop checking
        print_time = self.toolhead.get_last_move_time()
        endstop_triggers = []
        shared_completion = None
        for mcu_endstop, name in self.endstops:
            rest_time = self._calc_endstop_rate(mcu_endstop, movepos, speed)
            if shared_completion is None:
                wait = mcu_endstop.home_start(print_time, ENDSTOP_SAMPLE_TIME,
                                              ENDSTOP_SAMPLE_COUNT, rest_time,
                                              triggered=triggered)
            else:
                # The probe has already started the shared dispatch.  Arm the
                # safety endstop on it as a failsafe, so that either input
                # stops the move.
                wait = mcu_endstop.home_start(
                    print_time, ENDSTOP_SAMPLE_TIME, ENDSTOP_SAMPLE_COUNT,
                    rest_time, triggered=triggered,
                    trigger_completion=shared_completion)
            if self.shared_endstop_dispatch:
                shared_completion = wait
            endstop_triggers.append(wait)
        if self.shared_endstop_dispatch:
            all_endstop_trigger = shared_completion
        elif self.stepper_endstop is None:
            all_endstop_trigger = multi_complete(
                self.printer, endstop_triggers)
        else:
            all_endstop_trigger = multi_complete_any(
                self.printer, endstop_triggers)
        self.toolhead.dwell(HOMING_START_DELAY)
        # Issue move
        error = None
        try:
            self.toolhead.drip_move(movepos, speed, all_endstop_trigger)
        except self.printer.command_error as e:
            error = "Error during homing move: %s" % (str(e),)
        # Wait for endstops to trigger
        trigger_times = {}
        move_end_print_time = self.toolhead.get_last_move_time()
        shared_dispatch_result = None
        shared_trigger_times = {}
        for mcu_endstop, name in self.endstops:
            try:
                if self.shared_endstop_dispatch:
                    if shared_dispatch_result is None:
                        trigger_time, shared_dispatch_result = \
                            mcu_endstop.home_wait(
                                move_end_print_time,
                                return_dispatch_result=True)
                    else:
                        trigger_time = mcu_endstop.home_wait(
                            move_end_print_time,
                            dispatch_result=shared_dispatch_result)
                    shared_trigger_times[name] = trigger_time
                else:
                    trigger_time = mcu_endstop.home_wait(move_end_print_time)
            except self.printer.command_error as e:
                if error is None:
                    error = "Error during homing %s: %s" % (name, str(e))
                continue
            if not self.shared_endstop_dispatch:
                if trigger_time > 0.:
                    trigger_times[name] = trigger_time
                elif check_triggered and error is None:
                    error = "No trigger on %s after full movement" % (name,)
        if self.shared_endstop_dispatch:
            # Query all inputs after both endstop channels have been
            # disarmed.  A shared trsync stop can leave the non-triggering
            # channel's cached state asserted, so prefer a live probe trigger
            # when both inputs appear active.
            shared_states = {
                name: mcu_endstop.query_endstop(move_end_print_time)
                for mcu_endstop, name in self.endstops}
            if shared_states.get(self.stepper_endstop, False):
                trigger_times[self.stepper_endstop] = (
                    shared_trigger_times.get(self.stepper_endstop)
                    or move_end_print_time)
            elif shared_states.get("safety_endstop", False):
                # The safety input may be the channel that stopped the
                # shared trsync move.  Use its actual trigger timestamp for
                # the primary probe as well, otherwise probe_pos handling
                # falls back to move_end_print_time (the planned end of the
                # descent, often position_min) and corrupts toolhead Z.
                safety_trigger_time = (
                    shared_trigger_times.get("safety_endstop")
                    or move_end_print_time)
                trigger_times["safety_endstop"] = safety_trigger_time
                if self.stepper_endstop is not None:
                    trigger_times[self.stepper_endstop] = safety_trigger_time
            elif check_triggered and error is None:
                error = "No trigger on %s after full movement" % (
                    self.stepper_endstop,)
        self.trigger_times = trigger_times
        # Determine stepper halt positions
        self.toolhead.flush_step_generation()
        for sp in self.stepper_positions:
            tt = trigger_times.get(sp.endstop_name, move_end_print_time)
            sp.note_home_end(tt)
        if probe_pos:
            halt_steps = {sp.stepper_name: sp.halt_pos - sp.start_pos
                          for sp in self.stepper_positions}
            trig_steps = {sp.stepper_name: sp.trig_pos - sp.start_pos
                          for sp in self.stepper_positions}
            if "safety_endstop" in trigger_times:
                # A shared endstop dispatch stops the move at whichever
                # input triggers first.  If that input is the safety
                # endstop, the probe trigger position is not valid.  Use the
                # actual halted stepper positions so the toolhead position is
                # synchronized before probe recovery moves it again.
                # Otherwise the planned probe endpoint (often position_min)
                # can survive the safety recovery as a false Z coordinate.
                trig_steps = halt_steps
            haltpos = trigpos = self.calc_toolhead_pos(kin_spos, trig_steps)
            if trig_steps != halt_steps:
                haltpos = self.calc_toolhead_pos(kin_spos, halt_steps)
            self.toolhead.set_position(haltpos)
            for sp in self.stepper_positions:
                sp.verify_no_probe_skew(haltpos)
        else:
            haltpos = trigpos = movepos
            over_steps = {sp.stepper_name: sp.halt_pos - sp.trig_pos
                          for sp in self.stepper_positions}
            if any(over_steps.values()):
                self.toolhead.set_position(movepos)
                halt_kin_spos = {s.get_name(): s.get_commanded_position()
                                 for s in kin.get_steppers()}
                haltpos = self.calc_toolhead_pos(halt_kin_spos, over_steps)
            self.toolhead.set_position(haltpos)
        # Signal homing/probing move complete
        try:
            self.printer.send_event("homing:homing_move_end", self)
        except self.printer.command_error as e:
            if error is None:
                error = str(e)
        if error is not None:
            raise self.printer.command_error(error)
        return trigpos
    def check_no_movement(self):
        if self.printer.get_start_args().get('debuginput') is not None:
            return None
        for sp in self.stepper_positions:
            if sp.start_pos == sp.trig_pos:
                return sp.endstop_name
        return None

# State tracking of homing requests
class Homing:
    def __init__(self, printer):
        self.printer = printer
        self.toolhead = printer.lookup_object('toolhead')
        self.changed_axes = []
        self.trigger_mcu_pos = {}
        self.adjust_pos = {}
    def set_axes(self, axes):
        self.changed_axes = axes
    def get_axes(self):
        return self.changed_axes
    def get_trigger_position(self, stepper_name):
        return self.trigger_mcu_pos[stepper_name]
    def set_stepper_adjustment(self, stepper_name, adjustment):
        self.adjust_pos[stepper_name] = adjustment
    def _fill_coord(self, coord):
        # Fill in any None entries in 'coord' with current toolhead position
        thcoord = list(self.toolhead.get_position())
        for i in range(len(coord)):
            if coord[i] is not None:
                thcoord[i] = coord[i]
        return thcoord
    def set_homed_position(self, pos):
        self.toolhead.set_position(self._fill_coord(pos))
    def _set_start_position(self, forcepos):
        homing_axes = "".join(["xyz"[axis] for axis in range(3)
                               if forcepos[axis] is not None])
        startpos = self._fill_coord(forcepos)
        self.toolhead.set_position(startpos, homing_axes=homing_axes)
    def _retract_move(self, homing_info, forcepos, movepos):
        # Determine retract position and move to it
        startpos = self._fill_coord(forcepos)
        homepos = self._fill_coord(movepos)
        axes_d = [hp - sp for hp, sp in zip(homepos, startpos)]
        move_d = math.sqrt(sum([d*d for d in axes_d[:3]]))
        retract_r = min(1., homing_info.retract_dist / move_d)
        retractpos = [hp - ad * retract_r
                      for hp, ad in zip(homepos, axes_d)]
        self.toolhead.move(retractpos, homing_info.retract_speed)
        # Force new kinematic position
        startpos = [rp - ad * retract_r
                    for rp, ad in zip(retractpos, axes_d)]
        self.toolhead.set_position(startpos)
        return homepos
    def _do_home_rails(self, rails, forcepos, movepos):
        # Notify of upcoming homing operation
        self.printer.send_event("homing:home_rails_begin", self, rails)
        # Alter kinematics class to think printer is at forcepos
        homepos = self._fill_coord(movepos)
        self._set_start_position(forcepos)
        # Perform first home
        endstops = [es for rail in rails for es in rail.get_endstops()]
        homing_info = rails[0].get_homing_info()
        hmove = HomingMove(self.printer, endstops)
        hmove.homing_move(homepos, homing_info.speed)
        # Perform second home
        if homing_info.retract_dist:
            homepos = self._retract_move(homing_info, forcepos, movepos)
            # Home again
            hmove = HomingMove(self.printer, endstops)
            hmove.homing_move(homepos, homing_info.second_homing_speed)
            if hmove.check_no_movement() is not None:
                raise self.printer.command_error(
                    "Endstop %s still triggered after retract"
                    % (hmove.check_no_movement(),))
        # Signal home operation complete
        self.toolhead.flush_step_generation()
        self.trigger_mcu_pos = {sp.stepper_name: sp.trig_pos
                                for sp in hmove.stepper_positions}
        self.adjust_pos = {}
        self.printer.send_event("homing:home_rails_end", self, rails)
        if any(self.adjust_pos.values()):
            # Apply any homing offsets
            kin = self.toolhead.get_kinematics()
            homepos = self.toolhead.get_position()
            kin_spos = {s.get_name(): (s.get_commanded_position()
                                       + self.adjust_pos.get(s.get_name(), 0.))
                        for s in kin.get_steppers()}
            newpos = kin.calc_position(kin_spos)
            for axis in range(3):
                if forcepos[axis] is not None:
                    if newpos[axis] is None:
                        raise self.printer.command_error(
                            "Cannot determine position of toolhead on "
                            "axis %s after homing" % "xyz"[axis])
                    homepos[axis] = newpos[axis]
            self.toolhead.set_position(homepos)
    def _create_probe_gcmd(self, attempt_num, probe_speed):
        gcode = self.printer.lookup_object('gcode')
        params = {'HOME_ATTEMPT_NUM': str(attempt_num), 'SAMPLES': '1',
                  'PROBE_SPEED': str(probe_speed)}
        return gcode.create_gcode_command("G28", "", params)
    def _probing_home(self, probe_session, attempt_num, probe_speed):
        # Run probe
        gcmd = self._create_probe_gcmd(attempt_num, probe_speed)
        probe_session.run_probe(gcmd)
        ppos = probe_session.pull_probed_results()[0]
        # Update toolhead position
        curpos = self.toolhead.get_position()
        curpos[2] -= ppos.bed_z
        self.toolhead.set_position(curpos)
    def _do_home_z_via_probe(self, rails, forcepos, movepos):
        if movepos[0] is not None or movepos[1] is not None:
            raise self.printer.command_error(
                "Can only home Z with probe:z_virtual_endstop")
        endstops = [es for rail in rails for es in rail.get_endstops()]
        homing_info = rails[0].get_homing_info()
        # Create probe session
        probe = self.printer.lookup_object("probe")
        gcmd = self._create_probe_gcmd(1, homing_info.speed)
        probe_session = probe.start_probe_session(gcmd)
        # Alter kinematics class to think printer is at forcepos
        self._set_start_position(forcepos)
        # Perform first home
        self._probing_home(probe_session, 1, homing_info.speed)
        # Perform second home
        if homing_info.retract_dist:
            self._retract_move(homing_info, forcepos, movepos)
            # Home again
            self._probing_home(probe_session, 2,
                               homing_info.second_homing_speed)
        probe_session.end_probe_session()
    def home_rails(self, rails, forcepos, movepos):
        # Check if this is actually a Z home via probe request
        endstops = [es for rail in rails for es in rail.get_endstops()]
        probe_endstops = [hasattr(e[0], "get_position_endstop")
                          for e in endstops]
        if any(probe_endstops):
            # Perform Z home via probe
            if len(probe_endstops) != 1:
                raise self.printer.command_error(
                    "Can't home to mix of probe:z_virtual_endstop rails")
            self._do_home_z_via_probe(rails, forcepos, movepos)
        else:
            # Perform normal home to endstops
            self._do_home_rails(rails, forcepos, movepos)
        self.printer.send_event("homing:home_axes", self)

class PrinterHoming:
    def __init__(self, config):
        self.printer = config.get_printer()
        # Register g-code commands
        gcode = self.printer.lookup_object('gcode')
        gcode.register_command('G28', self.cmd_G28)
    def manual_home(self, toolhead, endstops, pos, speed,
                    probe_pos, triggered, check_triggered):
        hmove = HomingMove(self.printer, endstops, toolhead)
        try:
            epos = hmove.homing_move(pos, speed, probe_pos=probe_pos,
                                     triggered=triggered,
                                     check_triggered=check_triggered)
        except self.printer.command_error:
            if self.printer.is_shutdown():
                raise self.printer.command_error(
                    "Homing failed due to printer shutdown")
            raise
        return epos
    def check_probe_first_home(self, gcmd):
        return (gcmd.get_command() == 'G28'
                and gcmd.get("HOME_ATTEMPT_NUM", None) == '1')
    def probing_move(self, mcu_probe, pos, speed, check_movement=True,
                     safety_endstop=None):
        endstops = [(mcu_probe, "probe")]
        if safety_endstop is not None:
            endstops.append((safety_endstop, "safety_endstop"))
        hmove = HomingMove(
            self.printer, endstops, stepper_endstop="probe",
            shared_endstop_dispatch=safety_endstop is not None)
        try:
            epos = hmove.homing_move(pos, speed, probe_pos=True)
        except self.printer.command_error:
            if self.printer.is_shutdown():
                raise self.printer.command_error(
                    "Probing failed due to printer shutdown")
            raise
        if "safety_endstop" in hmove.trigger_times:
            raise ProbeSafetyError("Safety endstop triggered during probe")
        if check_movement and hmove.check_no_movement() is not None:
            raise self.printer.command_error(
                "Probe triggered prior to movement")
        return epos
    def cmd_G28(self, gcmd):
        # Move to origin
        axes = []
        for pos, axis in enumerate('XYZ'):
            if gcmd.get(axis, None) is not None:
                axes.append(pos)
        if not axes:
            axes = [0, 1, 2]
        homing_state = Homing(self.printer)
        homing_state.set_axes(axes)
        kin = self.printer.lookup_object('toolhead').get_kinematics()
        try:
            kin.home(homing_state)
        except self.printer.command_error:
            if self.printer.is_shutdown():
                raise self.printer.command_error(
                    "Homing failed due to printer shutdown")
            self.printer.lookup_object('stepper_enable').motor_off()
            raise

def load_config(config):
    return PrinterHoming(config)
