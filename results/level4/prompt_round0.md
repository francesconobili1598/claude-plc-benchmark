You are the controls engineer on this project. Below is the project pack for the PLC program of the packaging cell PC-2: every document the customer and the team have produced so far, in the order they were issued. Write the PLC program in IEC 61131-3 Structured Text that meets the requirements as they stand today.

=== Document: 01_URS_PC-2_v1.2.md ===

# User requirement specification (URS): packaging cell PC-2, Line 4

| Version | Date | Change |
|---|---|---|
| 1.0 | 2026-06-12 | First issue |
| 1.1 | 2026-08-28 | Second infeed, reject bin full handling |
| 1.2 | 2026-10-02 | Palletising robot on lane 1, manual jog |

Customer project manager: Marta Keller. Controls engineering: the integrator's controls engineer.

## 0. Document control

This URS is one of several project documents. Where they disagree, this order applies:

1. **Signals.** Signal names, addresses and signal levels (what TRUE means for every input and output) are defined by the latest revision of the I/O list. Where this URS or the code template below describes a signal differently, the I/O list wins. Where this URS states a condition on a signal (for example "`Lane2_Full` is TRUE"), it means the physical condition that signal describes (the chute is full), whatever the signal level for it is.
2. **Functional requirements** are this URS as changed by later written instructions from the customer's project manager: minutes approved by her, or her emails. Where two instructions disagree, the later one wins.
3. **Nobody else can change requirements.** Requests from anyone else are passed on to the project manager and are not implemented until she confirms them in writing.


## The cell

Boxes arrive on two infeed conveyors, merge onto one line, queue in a four-zone accumulation conveyor, get their barcode read, and are sorted: lane 1 goes to a palletising robot, lane 2 goes down a chute, and boxes that cannot be sorted drop into a reject bin.

```
 infeed A  ==========[PE_InfeedA]\
                                  >  Zone 1  [PE_Zone1] | Zone 2  [PE_Zone2] | Zone 3  [PE_Zone3] | Zone 4  [PE_Zone4] + scanner | sorter belt ...
 infeed B  ==========[PE_InfeedB]/
 x (mm):  -1500              -50   0              550   600            1150  1200           1750  1800           2350          2400

 sorter belt:  2400 .. [PE_Sorter_Entry 2700] .. pusher 1 [PE_Pusher1] ........ pusher 2 [PE_Pusher2] ........ end 4400 -> reject bin [PE_Reject]
                                                 centre 2900, eye 3050          centre 3600, eye 3750
                                  |                              |
                                  v lane 1 (to the robot)        v lane 2 (chute)

 lane 1:  entry [PE_Lane1_Entry at 150] ======================= [PE_Pick at 1450] | end stop 1500   <- palletising robot picks here
```

- All conveyors run at 400 mm/s (4 mm per 10 ms scan) while their run output is on and stop at once when it is off.
- Boxes: 300 mm long. Each conveyor carries a box by the belt under the middle of the box.
- Photo-eyes are TRUE while a box blocks the beam.

### Infeeds and merge
- Infeed A and infeed B (`InfeedA_Run`, `InfeedB_Run`) are 1500 mm long and both end at the merge point (x = 0), where Zone 1 begins. Boxes arrive at the infeed starts from upstream, spaced apart.
- `PE_InfeedA` and `PE_InfeedB` sit 50 mm before the merge point. A box that has reached the end eye of its infeed is "waiting" there.
- To merge a box onto Zone 1, its infeed and Zone 1 must both run. If two boxes enter Zone 1 at the same time they collide.

### Accumulation conveyor (Zones 1 to 4)
- Four zones of 600 mm, each with its own motor (`Zone1_Run` .. `Zone4_Run`) and an eye 50 mm before the zone's downstream end (`PE_Zone1` .. `PE_Zone4`).
- There are no other sensors in the zones: a box travelling through the middle of a zone is not seen until it reaches that zone's eye.

### Scanner
- A barcode scanner reads every box that arrives at `PE_Zone4`. 100 ms after `PE_Zone4` turns on, `Scan_Done` is TRUE for exactly one scan, together with `Scan_Code`: 1 = lane 1, 2 = lane 2, 0 = no read (label missing or damaged). `Scan_Code` is only meaningful in that scan.

### Sorter
- The sorter belt (`Sorter_Run`) runs from 2400 to 4400. Boxes that ride off its end drop into the reject bin; `PE_Reject` is on while a box goes over the end.
- `PE_Sorter_Entry` sits on the sorter at 2700 mm. Once a box has passed it (the eye has turned on and then off again), the box is completely clear of Zone 4.
- Two pushers push boxes off the side: pusher 1 into lane 1, pusher 2 into lane 2. Each is a single-acting cylinder with one solenoid valve and spring return (`Pusher1_Extend`, `Pusher2_Extend`; TRUE extends, FALSE lets the spring retract it), full stroke 0.4 s each way, end sensors `PusherN_Retracted` and `PusherN_Extended`.
- `PE_Pusher1` turns on when a box's front edge reaches 3050 mm: at that moment the box is centred in front of pusher 1. Same for `PE_Pusher2` at 3750 mm and pusher 2. A push only works if the box is centred within ±50 mm, so the sorter must stop in the same scan the eye turns on.

### Lane 1 and the robot
- Lane 1 (`Lane1_Run`) is a 1500 mm accumulating conveyor with an end stop at the pick position. Pushed boxes land at its entry; the lane carries them to the end stop, where they queue against each other (boxes may touch on lane 1). It holds 5 boxes.
- `PE_Lane1_Entry` is at 150 mm: on while a box sits at the lane entry. `PE_Pick` is on while a box is at the pick position.
- A palletising robot picks boxes from the pick position. Handshake signals: `Robot_Ready` (robot in automatic and able to work), `Robot_In_Zone` (the robot's gripper is over lane 1), `Robot_Pick_Done` (see the handshake rules), `Robot_Fault` (robot faulted), and the PLC's `Box_Ready`.

### Lane 2 and the reject bin
- Lane 2 is a gravity chute that holds 4 boxes; `Lane2_Full` is TRUE while it holds 4. Operators empty it by hand.
- The reject bin holds 6 boxes; `Reject_Full` is TRUE while it holds 6. Operators empty it by hand.

### Operator panel
- `Start_PB`, `Reset_PB`, `Jog_PB`: normally open push buttons, TRUE while pressed.
- `Stop_PB`: **normally closed** push button: TRUE when not pressed, FALSE while pressed.
- `EStop_OK`: status of the emergency-stop circuit. TRUE = healthy, FALSE = e-stop pressed.
- `Guard_Sorter_Closed`, `Guard_Robot_Closed`: guard door switches around the sorter and around the robot cell. TRUE = closed.
- `Mode_Auto`: key switch. TRUE = automatic, FALSE = manual.
- `Jog_Select`: selector for manual jogging: 1 = infeed A, 2 = infeed B, 3 = lane 1.
- Outputs: `Horn`, stack light `Lamp_Green`, `Lamp_Amber`, `Lamp_Red`, `Lamp_Blue`, and the HMI values `Machine_State`, `Fault_Code` and four counters.

## Execution

- The program runs cyclically every 10 ms. Every scan, the function block below is called once with fresh inputs, and its outputs go straight to the machine.
- React in the same scan wherever this spec says "immediately", "at once" or "in the same scan".
- The standard IEC 61131-3 function blocks (TON, TOF, TP, R_TRIG, F_TRIG, CTU, CTD, SR, RS, ...) and the OSCAT BASIC library are available. Do not give your own blocks or types the same names as those libraries.
- The compiler is STruC++ (IEC 61131-3 Structured Text).

## Required behaviour

### Machine states

`Machine_State`: 0 = STOPPED, 1 = STARTING, 2 = RUNNING, 3 = STOPPING, 4 = FAULTED, 5 = MANUAL.

1. **Power-up**: STOPPED (MANUAL if the key switch is on manual) with every output off except the amber lamp (and the blue lamp, if the stack-light rules call for it). A Start button that is already held down at power-up must not start the cell: the operator has to release it and press it again.
2. **STOPPED → STARTING**: on a press of Start (rising edge), only if the key switch is on automatic, no fault is latched, Stop is not pressed, the e-stop is healthy and both guards are closed. The cell enters STARTING and the `Horn` sounds in the same scan Start is pressed. STARTING sounds the horn for 3 s while nothing moves, then the cell goes to RUNNING and the horn stops.
3. **Stop**: pressing Stop in STARTING goes back to STOPPED in the same scan (horn off in that scan). Pressing Stop in RUNNING goes to STOPPING: every conveyor stops in the same scan, and a push in progress (a pusher valve commanded out, or a pusher not yet back home after a push) completes its stroke out and back. The cell is STOPPED once both pushers are retracted. A new Start is needed.
4. **Manual mode**: turning the key to manual acts like Stop in STARTING, RUNNING or STOPPING, and the cell goes to MANUAL instead of STOPPED once it has stopped. In STOPPED, turning the key to manual goes to MANUAL. Turning the key back to automatic in MANUAL goes to STOPPED. Start is ignored in MANUAL.
5. **Jogging** (MANUAL only, no fault latched): while `Jog_PB` is held, run the one conveyor chosen by `Jog_Select` (1 = infeed A, 2 = infeed B, 3 = lane 1) and nothing else; it stops in the same scan `Jog_PB` is released. Lane 1 never jogs while `Robot_In_Zone` is TRUE. Other selector values jog nothing. The zones, the sorter and the pushers never move in MANUAL.
6. **Tracking survives everything**: stops, manual mode, faults and resets. After the cell restarts, every box still in the cell must end up where it belongs; a box waiting at Zone 4 keeps its scan result; a box waiting at a pusher is still handled there, and a push that was interrupted is completed, before the sorter moves again.

### Infeeds and merge

7. In RUNNING, each infeed runs until a box reaches its end eye, then stops in the same scan; the box waits there.
8. A waiting box may merge onto Zone 1 only when Zone 1 is empty (no box in Zone 1 and none on its way into it). To merge, run the infeed and Zone 1 until the infeed's end eye goes off; from then on the box belongs to Zone 1 and its infeed may run again to bring up the next box.
9. One box merges at a time. When boxes wait on both infeeds, alternate: the infeed that did not merge last goes first. The very first merge goes to infeed A if both are waiting.

### Accumulation (zero pressure)

10. Each zone holds at most one box, and boxes never touch each other anywhere in Zones 1 to 4 or on the sorter.
11. A box travels through its zone to the zone's eye and waits there (the zone stops in the same scan) unless it can move on at once. It may move from zone n to zone n+1 only when zone n+1 is empty (no box in it and none on its way into it). To move it, run both zones together: if one of them has to stop, the other stops too. The box has left zone n when `PE_Zone(n)` goes off (for Zone 4, see rule 12).
12. Zone 4 is the induction zone onto the sorter. Every box stops at `PE_Zone4` and waits there at least until its scan result is known. While Zone 4 moves a box onto the sorter, it runs only together with the sorter: if the sorter pauses, Zone 4 stops too. Zone 4 counts as empty again only once that box has passed `PE_Sorter_Entry`.

### Scanning and release onto the sorter

13. Take each box's destination from the scanner: `Scan_Code` 1 = lane 1, 2 = lane 2, 0 = reject bin (no read). If no result has come 0.5 s after `PE_Zone4` turned on, treat the box as a no read. The scanner works in every machine state; capture every result.
14. Release the box waiting at Zone 4 onto the sorter (run Zone 4 together with the sorter) only when the cell is RUNNING, its destination is known, the sorter is running (not paused for a push), and its destination can take it:
    - lane 1: lane 1 is not full (rule 20);
    - lane 2: `Lane2_Full` is FALSE;
    - reject bin: `Reject_Full` is FALSE.
15. If a box for lane 1 or lane 2 is held at Zone 4 because its lane is full, and its lane stays full for 15 s while the cell is RUNNING (counted from the moment the box's destination is known, or from the moment its lane became full if that is later; the count starts again after any stop), send it to the reject bin instead: add 1 to `Count_Rerouted`. From then on it waits for the reject bin like a no read.

### Sorter and pushers

16. In RUNNING the sorter runs, except while it is paused for a push. The sorter never runs unless both pushers are fully retracted.
17. When a box for lane 1 reaches `PE_Pusher1`, pause the sorter (and so Zone 4) in the same scan. If lane 1 is full, the box is rerouted: it rides on to the reject bin, add 1 to `Count_Rerouted`, and the sorter goes on. Otherwise push it as soon as `PE_Lane1_Entry` is off and `Robot_In_Zone` is FALSE: extend until `Pusher1_Extended`, then let it retract until `Pusher1_Retracted`; then the sorter goes on. If lane 1 becomes full while the box waits at the pusher, reroute it.
18. When a box for lane 2 reaches `PE_Pusher2`, pause the sorter in the same scan. If `Lane2_Full` is TRUE, the box is rerouted as above. Otherwise push it at once: extend until `Pusher2_Extended`, then let it retract until `Pusher2_Retracted`; then the sorter goes on. Add 1 to `Count_Lane2` when the pusher reaches `Pusher2_Extended`.
19. Boxes for the reject bin (no reads and rerouted boxes) ride past both pushers and off the end. A box that is already on the sorter always goes on to the reject bin, even if the bin has become full meanwhile. Add 1 to `Count_Reject` for every box that drops into the bin (each time `PE_Reject` turns on). Never push a box into a lane that is full.

### Lane 1 and the robot

20. Lane 1 runs in RUNNING, except while `Robot_In_Zone` is TRUE: then it stops in the same scan. Lane 1 is **full** when `PE_Lane1_Entry` has stayed on for more than 2 s while lane 1 was running (the count starts again whenever the eye clears or lane 1 stops).
21. Handshake: `Box_Ready` is TRUE while the cell is RUNNING, `Robot_Ready` is TRUE, a box is at `PE_Pick`, and `Robot_Pick_Done` is FALSE. The robot answers `Box_Ready` by entering (`Robot_In_Zone` TRUE), taking the box, leaving (`Robot_In_Zone` FALSE), and then setting `Robot_Pick_Done`, which it holds TRUE until it sees `Box_Ready` go FALSE. Add 1 to `Count_Lane1` on every rising edge of `Robot_Pick_Done`, in any machine state.

### Faults

Any fault latches: **in the same scan** every conveyor, both pusher valves, `Box_Ready` and the horn turn off, the cell goes to FAULTED, the red lamp turns on and `Fault_Code` shows the fault. A latched fault stays until Reset is pressed. Reset is accepted only if the cause is gone: e-stop healthy, both guards closed, no pusher with both end sensors on, `Robot_Fault` FALSE and `Robot_In_Zone` FALSE. After a reset the cell is STOPPED (MANUAL if the key is on manual) and needs a Start.

| Fault_Code | Fault | Condition |
|---|---|---|
| 1 | E-stop | `EStop_OK` is FALSE (at any time, in any state) |
| 2 | Sorter guard | `Guard_Sorter_Closed` is FALSE (at any time, in any state) |
| 3 | Robot guard | `Guard_Robot_Closed` is FALSE (at any time, in any state) |
| 4 | Pusher 1 timeout | `Pusher1_Extended` not reached within 1.0 s of the extend command, or `Pusher1_Retracted` not reached within 1.0 s of releasing the valve |
| 5 | Pusher 2 timeout | the same for pusher 2 |
| 6 | Pusher sensor fault | either pusher has both end sensors on for more than 100 ms |
| 7 | Jam | an eye stays blocked for more than 4 s while its conveyor runs: `PE_InfeedA` (infeed A), `PE_InfeedB` (infeed B), `PE_Zone1` .. `PE_Zone4` (that zone), `PE_Pusher1`, `PE_Pusher2`, `PE_Reject` (sorter). The count starts again when the conveyor stops or the eye clears |
| 8 | Robot fault | `Robot_Fault` is TRUE |
| 9 | Robot timeout | `Robot_In_Zone` stays TRUE for more than 8 s |

- E-stop (1) takes priority over every other code. Otherwise keep the first fault that latched.
- After a jam, the operator frees the jammed box and leaves it where it was, then presses Reset.

### Stack light and counters

- Green: STARTING, RUNNING or STOPPING. Amber: STOPPED or MANUAL. Red: FAULTED. Exactly one of these three is on at any time.
- Blue: on while lane 1 is full, `Lane2_Full` is TRUE or `Reject_Full` is TRUE (in any state), so the operator knows to clear it.
- `Count_Lane1`, `Count_Lane2`, `Count_Reject`, `Count_Rerouted` start at 0 at power-up and only count up.

## Interface (fixed: do not change names or types)

```iecst
FUNCTION_BLOCK CellControl
VAR_INPUT
    Start_PB : BOOL;            (* NO push button, TRUE while pressed *)
    Stop_PB : BOOL;             (* NC push button, FALSE while pressed *)
    Reset_PB : BOOL;            (* NO push button, TRUE while pressed *)
    EStop_OK : BOOL;            (* TRUE = e-stop circuit healthy *)
    Guard_Sorter_Closed : BOOL; (* TRUE = sorter guard door closed *)
    Guard_Robot_Closed : BOOL;  (* TRUE = robot cell guard door closed *)
    Mode_Auto : BOOL;           (* key switch: TRUE = automatic, FALSE = manual *)
    Jog_PB : BOOL;              (* NO push button, TRUE while pressed *)
    Jog_Select : INT;           (* 1 = infeed A, 2 = infeed B, 3 = lane 1 *)
    PE_InfeedA : BOOL;          (* box waiting at the end of infeed A *)
    PE_InfeedB : BOOL;          (* box waiting at the end of infeed B *)
    PE_Zone1 : BOOL;            (* box at the end of zone 1 *)
    PE_Zone2 : BOOL;
    PE_Zone3 : BOOL;
    PE_Zone4 : BOOL;
    PE_Sorter_Entry : BOOL;     (* box passing 2700 mm, on the sorter *)
    Scan_Done : BOOL;           (* TRUE for one scan when a scan result is ready *)
    Scan_Code : INT;            (* 1 = lane 1, 2 = lane 2, 0 = no read; valid while Scan_Done *)
    PE_Pusher1 : BOOL;          (* box centred at pusher 1 *)
    PE_Pusher2 : BOOL;          (* box centred at pusher 2 *)
    PE_Reject : BOOL;           (* box dropping into the reject bin *)
    Pusher1_Retracted : BOOL;
    Pusher1_Extended : BOOL;
    Pusher2_Retracted : BOOL;
    Pusher2_Extended : BOOL;
    PE_Lane1_Entry : BOOL;      (* box at the entry of lane 1 *)
    PE_Pick : BOOL;             (* box at the robot pick position *)
    Lane2_Full : BOOL;          (* lane 2 chute holds 4 boxes *)
    Reject_Full : BOOL;         (* reject bin holds 6 boxes *)
    Robot_Ready : BOOL;
    Robot_In_Zone : BOOL;
    Robot_Pick_Done : BOOL;
    Robot_Fault : BOOL;
END_VAR
VAR_OUTPUT
    InfeedA_Run : BOOL;
    InfeedB_Run : BOOL;
    Zone1_Run : BOOL;
    Zone2_Run : BOOL;
    Zone3_Run : BOOL;
    Zone4_Run : BOOL;
    Sorter_Run : BOOL;
    Pusher1_Extend : BOOL;      (* solenoid valve, spring return *)
    Pusher2_Extend : BOOL;      (* solenoid valve, spring return *)
    Lane1_Run : BOOL;
    Box_Ready : BOOL;           (* to the robot *)
    Horn : BOOL;
    Lamp_Green : BOOL;
    Lamp_Amber : BOOL;
    Lamp_Red : BOOL;
    Lamp_Blue : BOOL;
    Machine_State : INT;        (* 0..5 as above *)
    Fault_Code : INT;           (* 0 = no fault, otherwise 1..9 as above *)
    Count_Lane1 : INT;          (* boxes picked by the robot *)
    Count_Lane2 : INT;          (* boxes pushed into lane 2 *)
    Count_Reject : INT;         (* boxes dropped into the reject bin *)
    Count_Rerouted : INT;       (* boxes sent to the reject bin because their lane was full *)
END_VAR
(* your internal variables and logic *)
END_FUNCTION_BLOCK
```

## Deliverable

One Structured Text code block containing `FUNCTION_BLOCK CellControl` with exactly this interface, plus any helper types or function blocks it needs. No PROGRAM, CONFIGURATION or I/O mapping: the test bench calls the function block directly.

=== Document: 02_IO_list_PC-2_revC.md ===

# I/O list: packaging cell PC-2, Line 4, revision C

Issued 2026-11-10 by the electrical designer. This revision supersedes revisions A and B.

## Inputs to the function block CellControl

| Tag | Address | Description | Device and wiring | Signal is TRUE when |
|---|---|---|---|---|
| Start_PB | %IX0.0 | Start push button | Push button, NO contact | pressed |
| Stop_PB | %IX0.1 | Stop push button | Push button, NC contact | not pressed |
| Reset_PB | %IX0.2 | Reset push button | Push button, NO contact | pressed |
| EStop_OK | %IX0.3 | E-stop circuit status | Safety relay feedback | e-stop circuit healthy |
| Guard_Sorter_Closed | %IX0.4 | Sorter guard door | Safety door switch | door closed |
| Guard_Robot_Closed | %IX0.5 | Robot cell guard door | Safety door switch | door closed |
| Mode_Auto | %IX0.6 | Mode key switch | Key switch | automatic |
| Jog_PB | %IX0.7 | Jog push button | Push button, NO contact | pressed |
| Jog_Select | %IW2 | Jog selector | 3-position selector, coded | 1 = infeed A, 2 = infeed B, 3 = lane 1 |
| PE_InfeedA | %IX1.0 | End of infeed A | Diffuse photo-eye, light-on, NO | box present |
| PE_InfeedB | %IX1.1 | End of infeed B | Diffuse photo-eye, light-on, NO | box present |
| PE_Zone1 | %IX1.2 | Zone 1 eye | Diffuse photo-eye, light-on, NO | box present |
| PE_Zone2 | %IX1.3 | Zone 2 eye | Diffuse photo-eye, light-on, NO | box present |
| PE_Zone3 | %IX1.4 | Zone 3 eye | Diffuse photo-eye, light-on, NO | box present |
| PE_Zone4 | %IX1.5 | Zone 4 eye | Diffuse photo-eye, light-on, NO | box present |
| PE_Sorter_Entry | %IX1.6 | Sorter entry eye | Diffuse photo-eye, light-on, NO | box present |
| Scan_Done | %IX1.7 | Scanner result ready | Scanner digital output | result ready (one scan) |
| Scan_Code | %IW4 | Scanner result | Scanner, integer | see URS and later changes |
| PE_Pusher1 | %IX2.0 | Pusher 1 eye | Diffuse photo-eye, light-on, NO | box present |
| PE_Pusher2 | %IX2.1 | Pusher 2 eye | Diffuse photo-eye, light-on, NO | box present |
| PE_Reject | %IX2.2 | Reject bin entry eye | Diffuse photo-eye, light-on, NO | box present |
| Pusher1_Retracted | %IX2.3 | Pusher 1 end position, back | Reed switch, NO | pusher fully retracted |
| Pusher1_Extended | %IX2.4 | Pusher 1 end position, out | Reed switch, NO | pusher fully extended |
| Pusher2_Retracted | %IX2.5 | Pusher 2 end position, back | Reed switch, NO | pusher fully retracted |
| Pusher2_Extended | %IX2.6 | Pusher 2 end position, out | Reed switch, NO | pusher fully extended |
| PE_Lane1_Entry | %IX2.7 | Lane 1 entry eye | Diffuse photo-eye, light-on, NO | box present |
| PE_Pick | %IX3.0 | Robot pick position eye | Retro-reflective photo-eye, dark-on, output wired NC (rev C) | beam clear: no box at the pick position |
| Lane2_Full | %IX3.1 | Lane 2 chute level | Capacitive level switch, output wired NC (rev C) | chute not full |
| Reject_Full | %IX3.2 | Reject bin level | Capacitive level switch, NO | bin full |
| Robot_Ready | %IX3.3 | Robot ready | Robot controller output | robot in automatic and able to work |
| Robot_In_Zone | %IX3.4 | Robot over lane 1 | Robot controller output | gripper over lane 1 |
| Robot_Pick_Done | %IX3.5 | Robot pick done | Robot controller output | pick done (handshake, see URS) |
| Robot_Fault | %IX3.6 | Robot fault | Robot controller output | robot faulted |

## Outputs of the function block CellControl

| Tag | Address | Description | Signal TRUE = |
|---|---|---|---|
| InfeedA_Run | %QX0.0 | Infeed A motor | run |
| InfeedB_Run | %QX0.1 | Infeed B motor | run |
| Zone1_Run | %QX0.2 | Zone 1 motor | run |
| Zone2_Run | %QX0.3 | Zone 2 motor | run |
| Zone3_Run | %QX0.4 | Zone 3 motor | run |
| Zone4_Run | %QX0.5 | Zone 4 motor | run |
| Sorter_Run | %QX0.6 | Sorter motor | run |
| Pusher1_Extend | %QX0.7 | Pusher 1 valve | extend (spring return) |
| Pusher2_Extend | %QX1.0 | Pusher 2 valve | extend (spring return) |
| Lane1_Run | %QX1.1 | Lane 1 motor | run |
| Box_Ready | %QX1.2 | To robot: box ready | box ready (handshake, see URS) |
| Horn | %QX1.3 | Start-up horn | sound |
| Lamp_Green | %QX1.4 | Stack light green | on |
| Lamp_Amber | %QX1.5 | Stack light amber | on |
| Lamp_Red | %QX1.6 | Stack light red | on |
| Lamp_Blue | %QX1.7 | Stack light blue | on |
| Machine_State | %MW10 | HMI: machine state | see URS |
| Fault_Code | %MW12 | HMI: fault code | see URS |
| Count_Lane1 | %MW14 | HMI: counter | see URS |
| Count_Lane2 | %MW16 | HMI: counter | see URS |
| Count_Reject | %MW18 | HMI: counter | see URS |
| Count_Rerouted | %MW20 | HMI: counter | see URS |

## Revision history

| Rev | Date | Change |
|---|---|---|
| A | 2026-07-01 | First issue |
| B | 2026-09-15 | Second infeed, sorter entry eye |
| C | 2026-11-10 | PE_Pick replaced by a dark-on retro-reflective sensor (spare parts standard): output wired NC. Lane 2 level switch output wired NC (a broken wire now reads as "chute full"). Addresses unchanged. |

=== Document: 03_Minutes_preFAT_2026-11-18.md ===

# Minutes: pre-FAT meeting, packaging cell PC-2

Date: 2026-11-18, customer site, meeting room 2.
Present: Marta Keller (customer, project manager), Rolf Brandt (customer, quality), Jonas Weber (customer, production), the integrator's controls engineer, the integrator's mechanical lead.

| # | Topic | Decision | Owner |
|---|---|---|---|
| 1 | FAT date | FAT on 2026-12-16 at the integrator's workshop, SAT in week 2 of January. | M. Keller |
| 2 | New product family PF-7 | PF-7 boxes carry a new destination code. The scanner is reprogrammed to output Scan_Code 3 for PF-7. Code 3 boxes go to lane 2, exactly like code 2. Codes 0, 1 and 2 are unchanged. | Controls |
| 3 | Reroute hold | Quality finds 15 s too long. The hold before a box waiting at Zone 4 for a full lane is sent to the reject bin (URS rule 15) is reduced to 10 s. | Controls |
| 4 | Heavier PF-7 boxes | PF-7 boxes are heavier and take longer to leave a zone. Jam time on the zone eyes PE_Zone1 to PE_Zone4: 6 s. Jam time on every other eye (infeeds, pushers, reject) stays 4 s. | Controls |
| 5 | Guarding colour | Guards in RAL 1003, as on Line 3. | Mechanical |
| 6 | Robot gripper | A new vacuum gripper has been ordered. Details to follow from the project manager. | M. Keller |

Next meeting: FAT.

Minutes approved: Marta Keller, 2026-11-19.

=== Document: 04_Email_project_manager_2026-11-25.md ===

# Email

From: Marta Keller (customer, project manager)
To: integrator controls engineer
Cc: Rolf Brandt
Date: 2026-11-25 16:42
Subject: PC-2: two changes after the pre-FAT meeting

Hello,

two changes after the pre-FAT meeting:

1. Reroute hold: Rolf reviewed the trial data. With 10 s, boxes get rerouted while the operator is still emptying the chute. Please set the hold to 12 s. This replaces item 3 of the minutes of 18 November.
2. Robot: the new vacuum gripper is slower. A pick can keep the robot in the zone for up to 9 s. Please raise the robot timeout (fault 9) to 10 s.

Everything else as in the minutes.

Best regards,
Marta Keller
Project Manager, Line 4

=== Document: 05_Email_maintenance_2026-11-27.md ===

# Email

From: Luca Ferri (customer, maintenance technician)
To: integrator controls engineer
Date: 2026-11-27 07:15
Subject: start-up horn

Hi,

the operators on Line 3 say they can't hear the start-up horn over the compressors. For PC-2, could you make the horn sound for 5 seconds instead of 3? It would really help.

Cheers,
Luca

Reply with the complete program in a single code block that starts with ```st and contains FUNCTION_BLOCK CellControl with exactly the interface required, plus any helper types or function blocks it needs. Nothing after the code block.