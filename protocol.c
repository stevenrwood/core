/*
  protocol.c - controls grblHAL execution protocol and procedures

  Part of grblHAL

  Copyright (c) 2017-2026 Terje Io
  Copyright (c) 2011-2016 Sungeun K. Jeon for Gnea Research LLC
  Copyright (c) 2009-2011 Simen Svale Skogsrud

  grblHAL is free software: you can redistribute it and/or modify
  it under the terms of the GNU General Public License as published by
  the Free Software Foundation, either version 3 of the License, or
  (at your option) any later version.

  grblHAL is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; without even the implied warranty of
  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
  GNU General Public License for more details.

  You should have received a copy of the GNU General Public License
  along with grblHAL. If not, see <http://www.gnu.org/licenses/>.
*/

#include <stdlib.h>
#include <string.h>

#include "hal.h"
#include "nuts_bolts.h"
#include "nvs_buffer.h"
#include "override.h"
#include "state_machine.h"
#include "motion_control.h"
#include "sleep.h"
#include "protocol.h"
#include "machine_limits.h"
#include "report.h"
#include "task.h"
#include "modbus.h"

#ifndef RT_QUEUE_SIZE
#define RT_QUEUE_SIZE 16 // must be a power of 2
#endif

// Define line flags. Includes comment type tracking and line overflow detection.
typedef union {
    uint8_t value;
    struct {
        uint8_t overflow             :1,
                comment_parentheses  :1,
                comment_semicolon    :1,
                keep_rt_commands     :1,
                is_demarcate_command :1,
                unassigned           :3;
    };
} line_flags_t;

extern void task_execute_on_startup (void);

static struct line {
    uint_fast16_t pos;
    line_flags_t flags;
    char eol;
    char data[LINE_BUFFER_SIZE];
} line;
static char xcommand[LINE_BUFFER_SIZE];
static bool keep_rt_commands = false;
static bool echo_test_mode = false; // $ECHO=1/0 - RX-stream loopback test, see protocol_main_loop

#ifdef __IMXRT1062__
// Hang watchdog. Watches the EXECUTION side - the code in stepper.c (st_prep_buffer) that takes blocks off
// the planner queue and turns them into step segments - and asks one question: is there queued work that
// has stopped advancing? A systick task (watchdog_systick) logs a [MSG:WATCHDOG ...] + a full status report
// once the grace period below is used up and WDOG1's own hardware feed is about to be withheld (i.e. only
// when a reset is now imminent). Registered once (wd_installed) the first time protocol_main_loop runs, so
// it survives soft-reset re-entries without double-registering. Logs once per stall (wd_logged).
//
// THE PARSER KNOWS NOTHING ABOUT THIS, deliberately. Earlier revisions wrapped every
// system_execute_line/gc_execute_block call below in watchdog_begin(line)/watchdog_end(), i.e. the timer
// measured "has this dispatch returned yet". That conflates two completely different things - a dispatch
// not returning, and the machine not making progress - and the difference is not academic:
//
//   Confirmed on real hardware 2026-08-02. A job was drilling hole 7 of 12, cutting normally, when the
//   board was force-reset mid-plunge. The named culprit was "N962M5" - the program's FINAL M5, hundreds of
//   lines ahead of the cut in progress. Both facts are true at once: the parser runs far ahead of
//   execution, filling the planner queue, so it had already reached the trailing M5 while the machine was
//   still physically drilling hole 7. That M5 blocked inside spindle_ramp() (a software-timed PWM
//   step-down loop, gated on $539 spindle off delay), which cooperatively yields to
//   protocol_execute_realtime() via delay_sec() - so segment prep, motion and status reports all continued
//   perfectly normally. NOTHING was hung. But watchdog_end() for that M5 never came, the grace period ran
//   out, the feed was withheld, and WDOG1 reset a board that was cutting correctly at the time.
//
// Tying the timer to execution instead fixes that whole class at the root, and catches a strictly more
// dangerous failure than the old design ever could: work still queued but the steppers stopped dead
// mid-cut. Note what is given up - a wedge with an EMPTY queue and an idle machine (e.g. the 2026-07
// streamer-thread wedge, hal.stream.read stuck) no longer trips this, because an idle machine with nothing
// queued is indistinguishable from a machine legitimately waiting for the operator. That is the correct
// trade: nothing is physically at risk in that state, and force-resetting an idle board never helped.

// WDOG1's own hardware timeout is ~10s (WT(19), see hang_watchdog_init in usb_serial_ard.cpp: timeout
// = 0.5*(WT+1) sec). Give execution N full hardware-timeout periods with NO forward progress before we
// even start withholding the feed - WDOG1's own already-primed countdown then takes one more ~10s to
// actually reset the board, so total grace before a real reset is roughly (N+1)x this period. N is a
// $-setting (Setting_UserDefined_9, i.e. $459) rather than a fixed constant so it can be tuned per machine.
//
// This needs far less headroom than it did when the timer measured dispatch duration: the clock is now
// restarted by every completed step segment, so a slow multi-minute G1, a long $H homing cycle and a
// deliberately-paused hold all keep it fed continuously instead of racing it. N is really just "how long
// can queued motion plausibly stall without anything being wrong", which is short. Default 5 is left
// conservative; it can safely come down a long way.
#ifndef WATCHDOG_HARDWARE_PERIOD_MS
#define WATCHDOG_HARDWARE_PERIOD_MS 10000
#endif
#define WATCHDOG_STUCK_GRACE_MULTIPLIER_DEFAULT 5

static uint32_t nvs_address;
static uint8_t wd_grace_multiplier = WATCHDOG_STUCK_GRACE_MULTIPLIER_DEFAULT;

static void watchdog_settings_restore (void)
{
    wd_grace_multiplier = WATCHDOG_STUCK_GRACE_MULTIPLIER_DEFAULT;
    hal.nvs.memcpy_to_nvs(nvs_address, (uint8_t *)&wd_grace_multiplier, sizeof(wd_grace_multiplier), true);
}

static void watchdog_settings_load (void)
{
    if(hal.nvs.memcpy_from_nvs((uint8_t *)&wd_grace_multiplier, nvs_address, sizeof(wd_grace_multiplier), true) != NVS_TransferResult_OK)
        watchdog_settings_restore();
}

static void watchdog_settings_save (void)
{
    hal.nvs.memcpy_to_nvs(nvs_address, (uint8_t *)&wd_grace_multiplier, sizeof(wd_grace_multiplier), true);
}

PROGMEM static const setting_detail_t watchdog_settings[] = {
    { Setting_UserDefined_9, Group_General, "Hang watchdog grace period", "x hardware timeout", Format_Int8, "##0", "0", "20", Setting_NonCore, &wd_grace_multiplier, NULL, NULL },
};

PROGMEM static const setting_descr_t watchdog_settings_descr[] = {
    { Setting_UserDefined_9, "How many WDOG1 hardware-timeout periods (~10s each) queued motion may stop advancing "
                              "before the hang watchdog treats it as stuck and lets WDOG1 reset the board. The "
                              "timer is restarted by every completed step segment, so long moves, homing and feed "
                              "holds all keep it fed - this is really 'how long can queued motion plausibly stall "
                              "with nothing wrong', which is short. Set to 0 to disable the hardware reset entirely "
                              "- the soft [MSG:WATCHDOG...] log still fires, but WDOG1 is fed unconditionally."
    },
};

static setting_details_t watchdog_setting_details = {
    .settings = watchdog_settings,
    .n_settings = sizeof(watchdog_settings) / sizeof(setting_detail_t),
    .descriptions = watchdog_settings_descr,
    .n_descriptions = sizeof(watchdog_settings_descr) / sizeof(setting_descr_t),
    .save = watchdog_settings_save,
    .load = watchdog_settings_load,
    .restore = watchdog_settings_restore
};

// Called once from plugins_init.h, before settings are loaded from NVS - mirrors every other small
// settings-owning module in this codebase (see e.g. webui/login.c).
void watchdog_settings_init (void)
{
    if((nvs_address = nvs_alloc(sizeof(wd_grace_multiplier))))
        settings_register(&watchdog_setting_details);
}

static volatile uint32_t wd_start_ms = 0;
static volatile bool wd_logged = false, wd_installed = false;
static volatile uint32_t wd_line_number = 0;

// Hardware backstop (Teensy4/iMXRT1062-specific, see usb_serial_ard.cpp): hang_watchdog_feed feeds
// WDOG1, hang_watchdog_arm writes a reset-surviving record naming what was in flight (and feeds).
// watchdog_systick below feeds on every tick unless execution has stalled with work queued; arm is
// called only at the moment the feed is first withheld, so the next boot's report_crash_if_any() can
// name the line - see the note at that call site for why it is not armed per block.
extern void hang_watchdog_arm(const char *line);
extern void hang_watchdog_feed(void);

// EXECUTION-side liveness, called from stepper.c (st_prep_buffer) - the code that takes blocks OFF the
// planner queue the parser put them on and turns them into step segments. Nothing here is called by, or
// known to, the parser.
//
// Both of these only ever push the "last forward progress" timestamp forward; NEITHER arms or disarms
// anything. Whether a stall is even possible right now is re-derived from observable state on every tick
// in watchdog_systick, deliberately - see the note there. Anything latched here would be latched by code
// that stops running the moment the machine goes idle, which is exactly the bug this replaced.
//
// watchdog_exec_begin    - a planner block was just dequeued; also records its line number for the report.
// watchdog_exec_progress - a step segment was just completed. Called per segment (not per block) so a
//                          single legitimately long move - a slow G1 across the whole table is ONE planner
//                          block that can run for many minutes - keeps the watchdog fed the entire time.
void watchdog_exec_begin (uint32_t line_number)
{
    wd_line_number = line_number;
    wd_start_ms = hal.get_elapsed_ticks();
    wd_logged = false;
}

void watchdog_exec_progress (void)
{
    wd_start_ms = hal.get_elapsed_ticks();
}

// task_add_systick tasks are FOREGROUND tasks (foreground_task_ptr) - cooperatively driven from
// protocol_execute_realtime(), called once per protocol_main_loop iteration, NOT a real hardware
// ISR. So this runs on every idle/normal iteration (feeding WDOG1 is correct and safe there - the
// loop is making progress) and STOPS running entirely if the main loop is wedged so hard it never
// calls protocol_execute_realtime again - in which case WDOG1 is simply never fed and resets the
// board on its own, without needing anything here. The log fires exactly once, right as
// the feed is withheld: earlier revisions logged at a fixed 5s regardless of the (per-machine-tunable,
// often much longer) grace period, which meant a completely normal long-running operation printed an
// alarming-looking "[MSG:WATCHDOG...]" that meant nothing - the feed was never actually at risk yet.
// Logging only when the grace period (wd_grace_multiplier x WATCHDOG_HARDWARE_PERIOD_MS,
// Setting_UserDefined_9/$459) is used up means the message is only ever seen when a reset is now
// genuinely imminent (WDOG1's own already-primed ~10s countdown takes over from here).
// wd_grace_multiplier == 0 disables the hardware reset entirely - the feed is never withheld, so this
// never logs either.
//
// The stall test is POSITIVE and RE-DERIVED EVERY TICK, never latched: count only while the machine is in
// a state that should be actively consuming queued motion (STATE_CYCLE/STATE_HOMING/STATE_JOG) AND the
// planner actually still holds a block. Anything else - idle, held, alarmed, parked in a tool change,
// door open, asleep, or simply out of queued work - slides the clock forward and feeds unconditionally.
//
// This is deliberately not a list of exemptions off a latched "armed" flag. That was the first attempt and
// it force-reset a healthy machine within the hour, confirmed on real hardware 2026-08-02: the operator
// paused and pressed Stop after the 4th hole to change a feed, the queue was flushed (Bf:100) and the
// machine sat Idle - but the flag had been set by the last dequeue (line N382) inside st_prep_buffer(),
// and st_prep_buffer() stops being called once there is nothing to prep. So nothing ever cleared it, the
// timestamp never advanced, and WDOG1 reset an idle board 50s later. A disarm that lives inside the code
// it is meant to disarm cannot run when that code stops - hence: derive, don't latch.
static void watchdog_systick (void *data)
{
    if(!((state_get() & (STATE_CYCLE|STATE_HOMING|STATE_JOG)) && plan_get_current_block())) {
        wd_start_ms = hal.get_elapsed_ticks(); // keep sliding forward - don't log/withhold the instant this clears either
        wd_logged = false;
    } else {
        uint32_t stalled_ms = hal.get_elapsed_ticks() - wd_start_ms;

        if(wd_grace_multiplier > 0 && stalled_ms >= wd_grace_multiplier * (uint32_t)WATCHDOG_HARDWARE_PERIOD_MS) {
            if(!wd_logged) {
                char record[48]; // "exec stalled at line N" (22) + up to 10 digits + NUL

                wd_logged = true;

                // Write the retained (survives-reset) record lazily, HERE, rather than on every dequeue:
                // hang_watchdog_arm() CRCs a 112-byte buffer and does three dcache flushes, which is far
                // too expensive to run per planner block in the segment-prep path. Cost is irrelevant once
                // per stall. Tradeoff: if the board is reset by WDOG1 without this ever running (a total
                // main-loop wedge, where the systick task itself stops being pumped), the next boot reports
                // "no valid record" instead of naming a line - the status reports already in the sender's
                // console log give the last executing line in that case.
                strcpy(record, "exec stalled at line N");
                strcat(record, uitoa(wd_line_number));
                hang_watchdog_arm(record);

                hal.stream.write_all("[MSG:WATCHDOG execution stalled for ");
                hal.stream.write_all(uitoa(wd_grace_multiplier));
                hal.stream.write_all("x hardware timeout (see $459) with work still queued, at line N");
                hal.stream.write_all(uitoa(wd_line_number));
                hal.stream.write_all(" - WDOG1 reset in ~10s unless it recovers]" ASCII_EOL);
                report_realtime_status(hal.stream.write_all, &hal.stream.report);
            }
            return; // withhold the feed - let WDOG1 run out
        }
    }

    hang_watchdog_feed();
}
#else
// The hang watchdog is Teensy4/iMXRT1062-only for now: its backstop is WDOG1 and the driver-side
// feed/arm/report hooks live in that driver (usb_serial_ard.cpp). Other drivers get no-op stubs so
// the shared call sites in stepper.c and plugins_init.h link unchanged. An RP2350 port would hook
// the pico-sdk hardware_watchdog here.
void watchdog_settings_init (void) {}
void watchdog_exec_begin (uint32_t line_number) { (void)line_number; }
void watchdog_exec_progress (void) {}
#endif // __IMXRT1062__

static void protocol_exec_rt_suspend (sys_state_t state);

// add gcode to execute not originating from normal input stream
FLASHMEM bool protocol_enqueue_gcode (char *gcode)
{
    bool ok = *xcommand == '\0' &&
               (state_get() == STATE_IDLE || (state_get() & (STATE_ALARM|STATE_JOG|STATE_TOOL_CHANGE))) &&
                 !((sys.rt_exec_state & (EXEC_MOTION_CANCEL|EXEC_MOTION_CANCEL_FAST))) &&
                  strlen(gcode) < sizeof(xcommand);

    if(ok && gc_state.flags.file_run)
        ok = gc_state.modal.program_flow != ProgramFlow_Running || strncmp((char *)gcode, "$J=", 3);

    if(ok)
        strcpy(xcommand, gcode);

    return ok;
}

FLASHMEM static void clear_line (struct line *line)
{
    line->pos = line->flags.value = 0;
    *line->data = *xcommand = line->eol = '\0';
}

FLASHMEM static void recheck_line (struct line *line)
{
    char *data = line->data;

    line->flags.value = 0;

    if(*data) do {

        switch(*data) {

            case '$':
            case '[':
                if(data == line->data)
                    line->flags.keep_rt_commands = On;
                break;

            case '(':
                if(!line->flags.keep_rt_commands && (line->flags.comment_parentheses = !line->flags.comment_semicolon))
                    line->flags.keep_rt_commands = !hal.driver_cap.no_gcode_message_handling; // Suspend real-time processing of printable command characters.
                break;

            case ')':
                if(!line->flags.comment_semicolon)
                    line->flags.comment_parentheses = line->flags.keep_rt_commands = Off;
                break;

            case ';':
                if(!line->flags.comment_parentheses) {
                    line->flags.keep_rt_commands = Off;
                    line->flags.comment_semicolon = On;
                }
                break;
        }
    } while(*++data != '\0');
}

/*
  grblHAL PRIMARY LOOP:
*/
bool protocol_main_loop (void)
{
    int32_t c;

    if(sys.alarm == Alarm_SelftestFailed) {
        sys.alarm = Alarm_None;
        system_raise_alarm(Alarm_SelftestFailed);
    } else if (hal.control.get_state().e_stop) {
        // Check for e-stop active. Blocks everything until cleared.
        system_raise_alarm(Alarm_EStop);
        grbl.report.feedback_message(Message_EStop);
    } else if(hal.control.get_state().motor_fault) {
        // Check for motor fault active. Blocks everything until cleared.
        system_raise_alarm(Alarm_MotorFault);
        grbl.report.feedback_message(Message_MotorFault);
    } else if(settings.probe.enable_protection && hal.control.get_state().probe_triggered) {
        system_raise_alarm(Alarm_ProbeProtect);
        grbl.report.feedback_message(Message_ProbeProtected);
    } else if (limits_homing_required()) {
        // Check for power-up and set system alarm if homing is enabled to force homing cycle
        // by setting grblHAL's alarm state. Alarm locks out all g-code commands, including the
        // startup scripts, but allows access to settings and internal commands.
        // Only a successful homing cycle '$H' will disable the alarm.
        // NOTE: The startup script will run after successful completion of the homing cycle. Prevents motion startup
        // blocks from crashing into things uncontrollably. Very bad.
        system_raise_alarm(Alarm_HomingRequired);
        grbl.report.feedback_message(Message_HomingCycleRequired);
    } else if (settings.limits.flags.hard_enabled &&
                settings.limits.flags.check_at_init &&
                 (limit_signals_merge(hal.limits.get_state()).value & sys.hard_limits.mask)) {
        if(sys.alarm == Alarm_LimitsEngaged && hal.control.get_state().limits_override)
            state_set(STATE_IDLE); // Clear alarm state to enable limit switch pulloff.
        else {
            // Check that no limit switches are engaged to make sure everything is good to go.
            system_raise_alarm(Alarm_LimitsEngaged);
            grbl.report.feedback_message(Message_CheckLimits);
        }
    } else if(sys.cold_start && (settings.flags.force_initialization_alarm || hal.control.get_state().reset)) {
        state_set(STATE_ALARM); // Ensure alarm state is set.
        grbl.report.feedback_message(Message_AlarmLock);
    } else if (state_get() & (STATE_ALARM|STATE_SLEEP)) {
        // Check for and report alarm state after a reset, error, or an initial power up.
        // NOTE: Sleep mode disables the stepper drivers and position can't be guaranteed.
        // Re-initialize the sleep state as an ALARM mode to ensure user homes or acknowledges.
        if(sys.alarm == Alarm_HomingRequired)
            sys.alarm = Alarm_None; // Clear Alarm_HomingRequired as the lock has been overridden by a soft reset.
        state_set(STATE_ALARM); // Ensure alarm state is set.
        grbl.report.feedback_message(Message_AlarmLock);
    } else {
        state_set(STATE_IDLE);
        // Check if the safety door is open.
        if (hal.signals_cap.safety_door_ajar && !settings.safety_door.flags.ignore_when_idle && hal.control.get_state().safety_door_ajar) {
            system_set_exec_state_flag(EXEC_SAFETY_DOOR);
            protocol_execute_realtime(); // Enter safety door mode. Should return as IDLE state.
        }
        if(sys.alarm_pending)
            system_raise_alarm(sys.alarm_pending);
        else {
            // All systems go!
            if(!settings.homing.flags.nx_scrips_on_homed_only)
                task_add_immediate(system_execute_startup, NULL); // Schedule startup script for execution.
        }
    }

    // Ensure spindle and coolant is switched off on a cold start
    if(sys.cold_start) {
        spindle_all_off(true);
        hal.coolant.set_state((coolant_state_t){0});
        sys.cold_start = false;
		system_set_exec_state_flag(EXEC_RT_COMMAND);  // execute any startup up tasks
    }

#ifdef __IMXRT1062__
    if(!wd_installed) {
        wd_installed = true;
        task_add_systick(watchdog_systick, NULL);
    }
#endif

    // ---------------------------------------------------------------------------------
    // Primary loop! Upon a system abort, this exits back to main() to reset the system.
    // This is also where grblHAL idles while waiting for something to do.
    // ---------------------------------------------------------------------------------

    clear_line(&line);

    while(true) {

        // Process one line of incoming stream data, as the data becomes available. Performs an
        // initial filtering by removing leading spaces and control characters.
        while((c = hal.stream.read()) != SERIAL_NO_DATA) {

            if(c == ASCII_CAN) {

                clear_line(&line);
                gc_state.last_error = Status_OK;

                if(state_get() == STATE_JOG) // Block all other states from invoking motion cancel.
                    system_set_exec_state_flag(EXEC_MOTION_CANCEL);

            } else if(c == ASCII_EOF) {
                if(grbl.on_file_end) {
                    status_code_t status;
                    if((status = grbl.on_file_end(hal.stream.file, gc_state.last_error)) != gc_state.last_error)
                        grbl.report.status_message((gc_state.last_error = (status == Status_Handled ? Status_OK : status)));
                }
            } else if(c == ASCII_LF || c == ASCII_CR) { // End of line reached

                // Check for possible secondary end of line character, do not process as empty line
                // if part of crlf (or lfcr pair) as this produces a possibly unwanted double response
                if(line.pos == 0 && line.eol && line.eol != c) {
                    line.eol = '\0';
                    continue;
                } else
                    line.eol = (char)c;

                if(!protocol_execute_realtime()) // Runtime command check point.
                    return !sys.flags.exit;      // Bail to calling function upon system abort

                line.data[line.pos] = '\0'; // Set string termination character.

#if REPORT_ECHO_LINE_RECEIVED
                report_echo_line_received(line.data);
#endif

                if(*line.data == CMD_PROGRAM_DEMARCATION && line.data[1] == '\0')
                    line.flags.is_demarcate_command = On;

                // Direct and execute one line of formatted input, and report status of execution.
                if(line.flags.overflow) // Report line overflow error.
                    gc_state.last_error = Status_Overflow;
                else if(*line.data == '\0') // Empty line. For syncing purposes.
                    gc_state.last_error = Status_OK;
                else if(!strncmp(line.data, "$ECHO=", 6)) {
                    // RX-stream loopback test: bounces every subsequent line straight back out,
                    // never reaching the g-code parser or motion system - lets a rapid-fire burst
                    // (e.g. mashing a jog button) be verified byte-for-byte against the RX line-ring
                    // buffer with zero risk of real movement. $ECHO=1 arms it, $ECHO=0 disarms.
                    echo_test_mode = line.data[6] != '0';
                    gc_state.last_error = Status_OK;
                } else if(echo_test_mode) {
                    hal.stream.write("[ECHO:");
                    hal.stream.write(line.data);
                    hal.stream.write("]" ASCII_EOL);
                    gc_state.last_error = Status_OK;
                } else if(*line.data == '$') {// grblHAL '$' system command
                    if((gc_state.last_error = system_execute_line(line.data, hal.stream.write)) == Status_LimitsEngaged) {
                        system_raise_alarm(Alarm_LimitsEngaged);
                        grbl.report.feedback_message(Message_CheckLimits);
                    }
                } else if(*line.data == '[' && grbl.on_user_command)
                    gc_state.last_error = grbl.on_user_command(line.data);
                else if(state_get() & (line.flags.is_demarcate_command ? STATE_JOG : (STATE_ALARM|STATE_ESTOP|STATE_JOG))) // Everything else is gcode. Block if in alarm, eStop or jog mode.
                    gc_state.last_error = Status_SystemGClock;
                else
#if COMPATIBILITY_LEVEL == 0
                if(gc_state.last_error == Status_OK || gc_state.last_error == Status_GcodeToolChangePending) // Block if error is active and not tool change pending.
#endif
                // Parse and execute g-code block.
                {
                    if((gc_state.last_error = gc_execute_block(line.data)) != Status_OK)
                        line.eol = '\0';
                }

                // Add a short delay for each block processed in Check Mode to
                // avoid overwhelming the sender with fast reply messages.
                // This is likely to happen when streaming is done via a protocol where
                // the speed is not limited to 115200 baud. An example is native USB streaming.
#if CHECK_MODE_DELAY
                if(state_get() == STATE_CHECK_MODE)
                    hal.delay_ms(CHECK_MODE_DELAY, NULL);
#endif
                if(ABORTED)
                    break;
                else
                    grbl.report.status_message(gc_state.last_error);

                // Reset tracking data for next line.
                line.pos = line.flags.value = 0;

            } else if(c != ASCII_BS && c <= (line.pos ? ' ' - 1 : ' '))
                continue; // Strip control characters and leading whitespace.
            else {
                switch(c) {

                    case '$':
                    case '[':
                        if(line.pos == 0)
                            line.flags.keep_rt_commands = On;
                        break;

                    case '(':
                        if(!line.flags.keep_rt_commands && (line.flags.comment_parentheses = !line.flags.comment_semicolon))
                            line.flags.keep_rt_commands = !hal.driver_cap.no_gcode_message_handling; // Suspend real-time processing of printable command characters.
                        break;

                    case ')':
                        if(!line.flags.comment_semicolon)
                            line.flags.comment_parentheses = line.flags.keep_rt_commands = Off;
                        break;

                    case ';':
                        if(!line.flags.comment_parentheses) {
                            line.flags.keep_rt_commands = Off;
                            line.flags.comment_semicolon = On;
                        }
                        break;

                    case ASCII_BS:
                    case ASCII_DEL:
                        if(line.pos) {
                            line.data[--line.pos] = '\0';
                            recheck_line(&line);
                        }
                        continue;
                }
                if(!(line.flags.overflow = line.pos >= (LINE_BUFFER_SIZE - 1)))
                    line.data[line.pos++] = c;
            }
        }

        // Handle extra command (internal stream)
        if(*xcommand) {

            if(*xcommand == '$') // grblHAL '$' system command
                system_execute_line(xcommand, hal.stream.write);
            else if(state_get() & (STATE_ALARM|STATE_ESTOP|STATE_JOG)) // Everything else is gcode. Block if in alarm, eStop or jog state.
                grbl.report.status_message(Status_SystemGClock);
            else { // Parse and execute g-code block.
                gc_execute_block(xcommand);
            }

            *xcommand = '\0';
        }

        // If there are no more characters in the input stream buffer to be processed and executed,
        // this indicates that g-code streaming has either filled the planner buffer or has
        // completed. In either case, auto-cycle start, if enabled, any queued moves.
        protocol_auto_cycle_start();

        if(!protocol_execute_realtime() && sys.abort) // Runtime command check point.
            return !sys.flags.exit;                   // Bail to main() program loop to reset system.

		if(sys.cancel)
        	sys.cancel = false;

        // Check for sleep conditions and execute auto-park, if timeout duration elapses.
        if(settings.flags.sleep_enable)
            sleep_check();
    }
}


// Block until all buffered steps are executed or in a cycle state. Works with feed hold
// during a synchronize call, if it should happen. Also, waits for clean cycle end.
bool protocol_buffer_synchronize (void)
{
    bool ok = true;

    // If system is queued, ensure cycle resumes if the auto start flag is present.
    protocol_auto_cycle_start();
    
    while((ok = protocol_execute_realtime()) && (plan_get_current_block() || state_get() == STATE_CYCLE));

    return ok;
}


// Auto-cycle start triggers when there is a motion ready to execute and if the main program is not
// actively parsing commands.
// NOTE: This function is called from the main loop, buffer sync, and mc_line() only and executes
// when one of these conditions exist respectively: There are no more blocks sent (i.e. streaming
// is finished, single commands), a command that needs to wait for the motions in the buffer to
// execute calls a buffer sync, or the planner buffer is full and ready to go.
void protocol_auto_cycle_start (void)
{
    if(!ABORTED && plan_get_current_block()) // Check if there are any blocks in the buffer.
        system_set_exec_state_flag(EXEC_CYCLE_START); // If so, execute them!
}


// This function is the general interface to grblHAL's real-time command execution system. It is called
// from various check points in the main program, primarily where there may be a while loop waiting
// for a buffer to clear space or any point where the execution time from the last check point may
// be more than a fraction of a second. This is a way to execute realtime commands asynchronously
// (aka multitasking) with grblHAL's g-code parsing and planning functions. This function also serves
// as an interface for the interrupts to set the system realtime flags, where only the main program
// handles them, removing the need to define more computationally-expensive volatile variables. This
// also provides a controlled way to execute certain tasks without having two or more instances of
// the same task, such as the planner recalculating the buffer upon a feedhold or overrides.
// NOTE: The sys_rt_exec_state variable flags are set by any process, step or input stream events, pinouts,
// limit switches, or the main program.
// Returns false if aborted
bool protocol_execute_realtime (void)
{
    if(protocol_exec_rt_system()) {

        sys_state_t state = state_get();

        if(sys.suspend)
            protocol_exec_rt_suspend(state);

#if NVSDATA_BUFFER_ENABLE
        if((state == STATE_IDLE || (state & (STATE_ALARM|STATE_ESTOP))) && settings_dirty.is_dirty && !gc_state.flags.file_run)
            nvs_buffer_sync_physical();
#endif
    }

    return !ABORTED;
}

FLASHMEM static void protocol_poll_cmd (void)
{
    int16_t c;

    if((c = hal.stream.read()) != SERIAL_NO_DATA) {

        if(c == ASCII_LF || c == ASCII_CR) { // End of line reached
            line.data[line.pos] = '\0';
            gc_state.last_error = *line.data == '\0' ? Status_OK : (*line.data == '$' ? system_execute_line(line.data, hal.stream.write) : Status_SystemGClock);
            line.pos = 0;
            *line.data = '\0';
            grbl.report.status_message(gc_state.last_error);
        } else if(c == ASCII_DEL || c == ASCII_BS) {
            if(line.pos)
                line.data[--line.pos] = '\0';
        } else if(line.pos == 0 ? c != ' ' : line.pos < (LINE_BUFFER_SIZE - 1))
            line.data[line.pos++] = c;

        line.flags.keep_rt_commands = line.pos && *line.data == '$';
    }
}

// Executes run-time commands, when required. This function primarily operates as grblHAL's state
// machine and controls the various real-time features grblHAL has to offer.
// NOTE: Do not alter this unless you know exactly what you are doing!
bool protocol_exec_rt_system (void)
{
    rt_exec_t rt_exec;
    bool killed = false;

    if(sys.rt_exec_alarm && (rt_exec = system_clear_exec_alarm())) { // Enter only if any bit flag is true

        if((sys.reset_pending = bit_istrue(sys.rt_exec_state, EXEC_RESET))) {
            // Kill spindle and coolant.
            killed = true;
            modbus_reset(sys.abort);
            spindle_all_off(true);
            hal.coolant.set_state((coolant_state_t){0});
        }

        // System alarm. Everything has shutdown by something that has gone severely wrong. Report
        // the source of the error to the user. If critical, grblHAL disables by entering an infinite
        // loop until system reset/abort.
        system_raise_alarm((alarm_code_t)rt_exec);

        if(killed) // Tell driver/plugins about reset.
            hal.driver_reset();

        // Halt everything upon a critical event flag. Currently hard and soft limits flag this.
        if((sys.blocking_event = alarm_is_critical((alarm_code_t)rt_exec))) {

            static const control_signals_t blocking_signals = { .e_stop = On, .motor_fault = On };

            system_set_exec_alarm(rt_exec);

            switch((alarm_code_t)rt_exec) {

                case Alarm_EStop:
                    if(hal.control.get_state().e_stop)
                        grbl.report.feedback_message(Message_EStop);
                    break;

                case Alarm_MotorFault:
                    grbl.report.feedback_message(Message_MotorFault);
                    break;

                default:
                    grbl.report.feedback_message(Message_CriticalEvent);
                    break;
            }

    		clear_line(&line);
            hal.stream.reset_read_buffer();

            system_clear_exec_state_flag(EXEC_RESET); // Disable any existing reset

            while(!(sys.abort = bit_istrue(sys.rt_exec_state, EXEC_RESET)) || (hal.control.get_state().bits & blocking_signals.bits)) {

                // Block everything, except reset and status reports, until user issues reset or power
                // cycles. Hard limits typically occur while unattended or not paying attention. Gives
                // the user and a GUI time to do what is needed before resetting, like killing the
                // incoming stream. The same could be said about soft limits. While the position is not
                // lost, continued streaming could cause a serious crash if by chance it gets executed.

                if(bit_istrue(sys.rt_exec_state, EXEC_STATUS_REPORT)) {
                    system_clear_exec_state_flag(EXEC_STATUS_REPORT);
                    report_realtime_status(hal.stream.write_all, &hal.stream.report);
                }

                protocol_poll_cmd();
                task_execute(false);
            }

            system_clear_exec_alarm(); // Clear alarm

            return false; // Nothing else to do but exit.
        }
    }

    if(sys.rt_exec_state && (rt_exec = system_clear_exec_states())) { // Get and clear volatile sys.rt_exec_state atomically.

        // Execute system abort.
        if((sys.reset_pending = bit_istrue(rt_exec, EXEC_RESET))) {

            alarm_code_t alarm;

            // Only place sys.abort is set true, when E-stop is not asserted.
            if(!(sys.abort = !hal.control.get_state().e_stop))
                alarm = Alarm_EStop;
            else if(hal.control.get_state().motor_fault) {
                sys.abort = false;
                alarm = Alarm_MotorFault;
            } else
                alarm = Alarm_None;

            if(!killed) {
                // Kill spindle and coolant.
                modbus_reset(sys.abort);
                spindle_all_off(true);
                hal.coolant.set_state((coolant_state_t){0});
            }

            if(alarm) {
                hal.stream.reset_read_buffer();
                system_raise_alarm(alarm);
                grbl.report.feedback_message(alarm == Alarm_EStop ? Message_EStop : Alarm_MotorFault);
            }

            if(!killed) // Tell driver/plugins about reset.
                hal.driver_reset();

            return !sys.abort; // Nothing else to do but exit.
        }

        if(rt_exec & EXEC_STOP) { // Experimental for now, must be verified. Do NOT move to interrupt context!

            // Note: homing cannot be cancelled with EXEC_STOP

            sys.cancel = true;
            sys.step_control.flags = 0;
            sys.flags.feed_hold_pending = Off;
            sys.override_delay.flags = 0;
            if(sys.override.control.sync)
                sys.override.control = gc_state.modal.override_ctrl;

            gc_state.flags.tool_change = false;

            modbus_reset(sys.abort);

            // Tell driver/plugins about reset.
            hal.driver_reset();

            if(!sys.flags.keep_input && hal.stream.suspend_read && hal.stream.suspend_read(false))
                hal.stream.cancel_read_buffer(); // flush pending blocks (after M6)

            sys.flags.keep_input = Off;

            if(sys.alarm_pending) {

                sys.position_lost = st_is_stepping();
                system_raise_alarm(sys.alarm_pending);

            } else if(st_is_stepping()) {

                state_update(EXEC_MOTION_CANCEL_FAST);

                do {
                    st_prep_buffer(); // Check and prep segment buffer.
                    task_execute(false);
                } while(st_is_stepping());

                rt_exec |= system_clear_exec_states();
            }

            gc_init(true);
            plan_reset();
            st_reset();
            sync_position();

            // Kill spindle and coolant. TODO: Check Mach3 behaviour?
            gc_spindle_off();
            gc_coolant((coolant_state_t){0});

            flush_override_buffers();

            if(!((state_get() == STATE_ALARM) && (sys.alarm == Alarm_LimitsEngaged || sys.alarm == Alarm_HomingRequired || sys.alarm == Alarm_ProbeProtect))) {
                state_set(hal.control.get_state().safety_door_ajar ? STATE_SAFETY_DOOR : STATE_IDLE);
                grbl.report.feedback_message(Message_Stop);
            }
        }

        // Execute and print status to output stream
        if(rt_exec & EXEC_STATUS_REPORT)
            report_realtime_status(hal.stream.write_all, &hal.stream.report);

        if(rt_exec & EXEC_GCODE_REPORT)
            report_gcode_modes(hal.stream.write);

        if(rt_exec & EXEC_TLO_REPORT)
            report_tool_offsets();

        // Execute and print PID log to output stream
        if (rt_exec & EXEC_PID_REPORT)
            report_pid_log();

        if(rt_exec & EXEC_RT_COMMAND)
            task_execute_on_startup();

        rt_exec &= ~(EXEC_STOP|EXEC_STATUS_REPORT|EXEC_GCODE_REPORT|EXEC_PID_REPORT|EXEC_TLO_REPORT|EXEC_RT_COMMAND); // clear requests already processed

        // Let state machine handle any remaining requests
        if(rt_exec)
            state_update(rt_exec);
    }

    task_execute(false);

    // Execute overrides.

    if(!sys.override_delay.feedrate && (rt_exec = get_feed_override())) {

        override_t new_f_override = sys.override.feed_rate;
        override_t new_r_override = sys.override.rapid_rate;

        do {

            switch(rt_exec) {

                case CMD_OVERRIDE_FEED_RESET:
                    new_f_override = DEFAULT_FEED_OVERRIDE;
                    break;

                case CMD_OVERRIDE_FEED_COARSE_PLUS:
                    new_f_override += FEED_OVERRIDE_COARSE_INCREMENT;
                    break;

                case CMD_OVERRIDE_FEED_COARSE_MINUS:
                    new_f_override -= FEED_OVERRIDE_COARSE_INCREMENT;
                    break;

                case CMD_OVERRIDE_FEED_FINE_PLUS:
                    new_f_override += FEED_OVERRIDE_FINE_INCREMENT;
                    break;

                case CMD_OVERRIDE_FEED_FINE_MINUS:
                    new_f_override -= FEED_OVERRIDE_FINE_INCREMENT;
                    break;

                case CMD_OVERRIDE_RAPID_RESET:
                    new_r_override = DEFAULT_RAPID_OVERRIDE;
                    break;

                case CMD_OVERRIDE_RAPID_MEDIUM:
                    new_r_override = RAPID_OVERRIDE_MEDIUM;
                    break;

                case CMD_OVERRIDE_RAPID_LOW:
                    new_r_override = RAPID_OVERRIDE_LOW;
                    break;

                case CMD_OVERRIDE_RAPID_EXTRA_LOW:
                    new_r_override = RAPID_OVERRIDE_EXTRA_LOW;
                    break;
            }

            new_f_override = constrain(new_f_override, MIN_FEED_RATE_OVERRIDE, MAX_FEED_RATE_OVERRIDE);

        } while((rt_exec = get_feed_override()));

        plan_feed_override(new_f_override, new_r_override);
    }

    if(!sys.override_delay.spindle && (rt_exec = get_spindle_override())) {

        bool spindle_stop = false;
        spindle_ptrs_t *spindle = gc_spindle_get(-1)->hal;
        override_t last_s_override = spindle->param->override_pct;

        do {

            switch(rt_exec) {

                case CMD_OVERRIDE_SPINDLE_RESET:
                    last_s_override = DEFAULT_SPINDLE_RPM_OVERRIDE;
                    break;

                case CMD_OVERRIDE_SPINDLE_COARSE_PLUS:
                    last_s_override += SPINDLE_OVERRIDE_COARSE_INCREMENT;
                    break;

                case CMD_OVERRIDE_SPINDLE_COARSE_MINUS:
                    last_s_override -= SPINDLE_OVERRIDE_COARSE_INCREMENT;
                    break;

                case CMD_OVERRIDE_SPINDLE_FINE_PLUS:
                    last_s_override += SPINDLE_OVERRIDE_FINE_INCREMENT;
                    break;

                case CMD_OVERRIDE_SPINDLE_FINE_MINUS:
                    last_s_override -= SPINDLE_OVERRIDE_FINE_INCREMENT;
                    break;

                case CMD_OVERRIDE_SPINDLE_STOP:
                    spindle_stop = !spindle_stop;
                    break;

                default:
                    if(grbl.on_unknown_accessory_override)
                        grbl.on_unknown_accessory_override(rt_exec);
                    break;
            }

            last_s_override = constrain(last_s_override, MIN_SPINDLE_RPM_OVERRIDE, MAX_SPINDLE_RPM_OVERRIDE);

        } while((rt_exec = get_spindle_override()));

        spindle_set_override(spindle, last_s_override);

        if (spindle_stop && state_get() == STATE_HOLD && gc_spindle_get(-1)->state.on) {
            // Spindle stop override allowed only while in HOLD state.
            // NOTE: Report flag is set in spindle_set_state() when spindle stop is executed.
            if (!sys.override.spindle_stop.value)
                sys.override.spindle_stop.initiate = On;
            else if (sys.override.spindle_stop.enabled)
                sys.override.spindle_stop.restore = On;
        }
    }

    if(!sys.override_delay.coolant && (rt_exec = get_coolant_override())) {

        coolant_state_t coolant_state = gc_state.modal.coolant;

        do {

            switch(rt_exec) {

                case CMD_OVERRIDE_COOLANT_MIST_TOGGLE:
                    if(hal.coolant_cap.mist && ((state_get() == STATE_IDLE) || (state_get() & (STATE_CYCLE | STATE_HOLD))))
                        coolant_state.mist = !coolant_state.mist;
                    break;

                case CMD_OVERRIDE_COOLANT_FLOOD_TOGGLE:
                    if(hal.coolant_cap.flood && ((state_get() == STATE_IDLE) || (state_get() & (STATE_CYCLE | STATE_HOLD))))
                        coolant_state.flood = !coolant_state.flood;
                    break;

                default:
                    if(grbl.on_unknown_accessory_override)
                        grbl.on_unknown_accessory_override(rt_exec);
                    break;
            }

        } while((rt_exec = get_coolant_override()));

      // NOTE: Since coolant state always performs a planner sync whenever it changes, the current
      // run state can be determined by checking the parser state.
        if(coolant_state.value != gc_state.modal.coolant.value) {
            gc_coolant(coolant_state); // Report flag set in gc_coolant().
            if(grbl.on_override_changed)
                grbl.on_override_changed(OverrideChanged_CoolantState);
        }
    }

    // End execute overrides.

    // Reload step segment buffer
    if (state_get() & (STATE_CYCLE | STATE_HOLD | STATE_SAFETY_DOOR | STATE_HOMING | STATE_SLEEP| STATE_JOG))
        st_prep_buffer();

    return !ABORTED;
}

// Handles grblHAL system suspend procedures, such as feed hold, safety door, and parking motion.
// The system will enter this loop, create local variables for suspend tasks, and return to
// whatever function that invoked the suspend, such that grblHAL resumes normal operation.
// This function is written in a way to promote custom parking motions. Simply use this as a
// template.
FLASHMEM static void protocol_exec_rt_suspend (sys_state_t state)
{
    if((sys.blocking_event = state == STATE_SLEEP)) {
		clear_line(&line);
        hal.stream.reset_read_buffer();
    }

    while(sys.suspend) {

        if(sys.abort)
            return;

        if(sys.blocking_event)
            protocol_poll_cmd();

        // Handle spindle overrides during suspend
        state_suspend_manager();

        // If door closed keep issuing door closed requests until resumed
        if(state_get() == STATE_SAFETY_DOOR && !hal.control.get_state().safety_door_ajar)
            system_set_exec_state_flag(EXEC_DOOR_CLOSED);

        // Check for sleep conditions and execute auto-park, if timeout duration elapses.
        // Sleep is valid for both hold and door states, if the spindle or coolant are on or
        // set to be re-enabled.
        if(settings.flags.sleep_enable)
            sleep_check();

        protocol_exec_rt_system();
    }
}

// Pick off (drop) real-time command characters from input stream.
// These characters are not passed into the main buffer,
// but rather sets system state flag bits for later execution by protocol_exec_rt_system().
// Called from input stream interrupt handler.
ISR_CODE bool ISR_FUNC(protocol_enqueue_realtime_command)(uint8_t c)
{
    static bool esc = false;

    bool drop = false;
    control_signals_t signals = {};

    // 1. Process characters in the ranges 0x - 1x and 8x-Ax
    // Characters with functions assigned are always acted upon even when the input stream
    // is redirected to a non-interactive stream such as from a SD card.

    switch((unsigned char)c) {

        case '\n':
        case '\r':
            break;

        case '$':
            if(line.pos == 0)
                line.flags.keep_rt_commands = !settings.flags.legacy_rt_commands;
            break;

        case CMD_STOP:
            system_set_exec_state_flag(EXEC_STOP);
        	clear_line(&line);
            hal.stream.cancel_read_buffer();
            drop = true;
            break;

        case CMD_RESET: // Call motion control reset routine.
            if(!hal.control.get_state().e_stop)
                mc_reset();
            drop = true;
            break;

#if COMPATIBILITY_LEVEL == 0
        case CMD_EXIT: // Call motion control reset routine.
            mc_reset();
            sys.flags.exit = On;
            drop = true;
            break;
#endif

        case CMD_STATUS_REPORT_ALL: // Add all statuses to report
            hal.stream.report.flags.value = report_get_rt_flags_all().value;
            system_set_exec_state_flag(EXEC_STATUS_REPORT);
            drop = true;
            break;

        case CMD_STATUS_REPORT:
        case 0x05:
            if(!sys.flags.auto_reporting) {
                hal.stream.report.flags.extended = settings.status_report.extended;
                system_set_exec_state_flag(EXEC_STATUS_REPORT);
            }
            drop = true;
            break;

        case CMD_CYCLE_START:
            signals.cycle_start = On;
            break;

        case CMD_FEED_HOLD:
            system_set_exec_state_flag(EXEC_FEED_HOLD);
            drop = true;
            break;

        case CMD_SAFETY_DOOR:
            if((drop = state_get() != STATE_SAFETY_DOOR)) {
            	sys.flags.is_parking = settings.parking.flags.enabled;
                system_set_exec_state_flag(EXEC_SAFETY_DOOR);
            }
            break;

        case CMD_JOG_CANCEL:
            drop = true;
            sys.flags.allow_pending_jog = Off;
            clear_line(&line);
            hal.stream.cancel_read_buffer();
#ifdef KINEMATICS_API // needed when kinematics algorithm segments long jog distances (as it blocks reading from input stream)
            if(state_get() & STATE_JOG) // Block all other states from invoking motion cancel.
                system_set_exec_state_flag(EXEC_MOTION_CANCEL);
#endif
            if(grbl.on_jog_cancel)
                grbl.on_jog_cancel(state_get());
            break;

        case CMD_GCODE_REPORT:
            system_set_exec_state_flag(EXEC_GCODE_REPORT);
            drop = true;
            break;

        case CMD_PROBE_CONNECTED_TOGGLE:
            if((drop = !!hal.probe.connected_toggle))
                task_add_immediate(probe_connected_event, (void *)2);
            break;

        case CMD_OPTIONAL_STOP_TOGGLE:
            if((drop = (signals.stop_enable = !hal.signals_cap.stop_enable))) // Not available as realtime command if HAL supports physical switch
                sys.flags.optional_stop_enable = !sys.flags.optional_stop_enable;
            break;

        case CMD_SINGLE_BLOCK_TOGGLE:
            if((drop = (signals.single_block = !hal.signals_cap.single_block))) // Not available as realtime command if HAL supports physical switch
                sys.flags.single_block = !sys.flags.single_block;
            break;

        case CMD_PID_REPORT:
            system_set_exec_state_flag(EXEC_PID_REPORT);
            drop = true;
            break;

        case CMD_MPG_MODE_TOGGLE:           // Switch off MPG mode
            if((drop = hal.stream.state.is_mpg))
                task_add_immediate(stream_mpg_set_mode, NULL);
            break;

        case CMD_AUTO_REPORTING_TOGGLE:
            if((drop = settings.report_interval != 0))
                sys.flags.auto_reporting = !sys.flags.auto_reporting;
            break;

        case CMD_SOFT_ESTOP:
            sys.flags.soft_estop = drop = true;
            hal.control.interrupt_callback((control_signals_t){ .e_stop = On });
            break;

        case CMD_OVERRIDE_FEED_RESET:
        case CMD_OVERRIDE_FEED_COARSE_PLUS:
        case CMD_OVERRIDE_FEED_COARSE_MINUS:
        case CMD_OVERRIDE_FEED_FINE_PLUS:
        case CMD_OVERRIDE_FEED_FINE_MINUS:
        case CMD_OVERRIDE_RAPID_RESET:
        case CMD_OVERRIDE_RAPID_MEDIUM:
        case CMD_OVERRIDE_RAPID_LOW:
        case CMD_OVERRIDE_RAPID_EXTRA_LOW:
            drop = true;
            enqueue_feed_override(c);
            break;

        case CMD_OVERRIDE_SPINDLE_RESET:
        case CMD_OVERRIDE_SPINDLE_COARSE_PLUS:
        case CMD_OVERRIDE_SPINDLE_COARSE_MINUS:
        case CMD_OVERRIDE_SPINDLE_FINE_PLUS:
        case CMD_OVERRIDE_SPINDLE_FINE_MINUS:
        case CMD_OVERRIDE_SPINDLE_STOP:
            drop = true;
            enqueue_spindle_override((uint8_t)c);
            break;

        case CMD_OVERRIDE_COOLANT_FLOOD_TOGGLE:
        case CMD_OVERRIDE_COOLANT_MIST_TOGGLE:
        case CMD_OVERRIDE_FAN0_TOGGLE:
            drop = true;
            enqueue_coolant_override((uint8_t)c);
            break;

        case ASCII_BS:
        case ASCII_DEL:
            drop = !!hal.stream.file; // Editing file streams is not allowed. TODO: Somehow add redirected streams.
            break;

        case CMD_REBOOT:
            if(esc && hal.reboot)
                hal.reboot(); // Force MCU reboot. This call should never return.
            break;

        default:
            if((unsigned char)c < ' ' || ((unsigned char)c > ASCII_DEL && (unsigned char)c <= 0xBF))
                drop = grbl.on_unknown_realtime_cmd == NULL || grbl.on_unknown_realtime_cmd(c);
            break;
    }

    // 2. Process printable ASCII characters and top-bit set characters
    //    If legacy realtime commands are disabled they are returned to the input stream
    //    when appearing in settings ($ commands) or comments.

    if(!drop) switch((unsigned char)c) {

        case CMD_STATUS_REPORT_LEGACY:
            if(!line.flags.keep_rt_commands || settings.flags.legacy_rt_commands) {
                system_set_exec_state_flag(EXEC_STATUS_REPORT);
                drop = true;
            }
            break;

        case CMD_CYCLE_START_LEGACY:
            signals.cycle_start = !line.flags.keep_rt_commands || settings.flags.legacy_rt_commands;
            break;

        case CMD_FEED_HOLD_LEGACY:
            if(!line.flags.keep_rt_commands || settings.flags.legacy_rt_commands) {
                system_set_exec_state_flag(EXEC_FEED_HOLD);
                drop = true;
            }
            break;

        default: // Drop top bit set characters
            drop = !(line.flags.keep_rt_commands || (unsigned char)c <= 0x7F);
            break;
    }

    esc = c == ASCII_ESC;

    if(signals.bits) {

        if(grbl.on_control_signals_changed)
            grbl.on_control_signals_changed(signals);

        if(signals.cycle_start) {
            system_set_exec_state_flag(EXEC_CYCLE_START);
            // Cancel any pending tool change
            gc_state.flags.tool_change = false;
            drop = true;
            if(grbl.on_cycle_start)
                grbl.on_cycle_start();
        }
    }

    return drop;
}

void protocol_execute_noop (sys_state_t state)
{
    (void)state;
}
