# Functional specification: box sorting station

You are the controls engineer. Write the PLC program for this machine in IEC 61131-3 Structured Text.

## The machine

A belt conveyor carries cardboard boxes past a height check. Tall boxes are pushed off the side into lane B by a pneumatic pusher. Short boxes ride to the end of the belt and drop into lane A.

```
 boxes in ->  [PE_Entry]      [PE_Low + PE_High]            [pusher]  [PE_Pusher]          -> lane A (end of belt)
 x (mm):  0       300                800                     1250..1550    1500                 2200
                                                              |
                                                              v lane B
```

- Belt: 200 mm/s when `Conveyor_Run` is on, stops at once when it is off. Boxes cannot move on their own.
- Boxes: 200 mm long. Tall or short. The gap between boxes can be as small as 50 mm, so several boxes can sit between the height check and the pusher at the same time.
- Photo-eyes (TRUE = beam blocked = box present):
  - `PE_Entry` at 300 mm.
  - `PE_Low` at 800 mm, low beam: sees every box.
  - `PE_High` at 800 mm, high beam: sees only tall boxes. It is only meaningful while `PE_Low` is on.
  - `PE_Pusher` at 1500 mm. It turns on when a box's front edge reaches 1500 mm. At that moment the box is centred in front of the pusher.
- Pusher: single-acting cylinder, one solenoid valve, spring return.
  - `Pusher_Extend` TRUE: the cylinder extends. FALSE: the spring retracts it.
  - Full stroke takes 0.4 s each way.
  - End sensors: `Pusher_Retracted` and `Pusher_Extended`.
  - A push only works if the box is centred in front of the pusher, within ±50 mm. The belt moves 2 mm per 10 ms scan, so the conveyor must stop in the same scan `PE_Pusher` turns on for a tall box.
- Operator panel:
  - `Start_PB`: normally open push button. TRUE while pressed.
  - `Stop_PB`: **normally closed** push button. TRUE when not pressed, FALSE while pressed.
  - `Reset_PB`: normally open push button. TRUE while pressed.
  - `EStop_OK`: status of the emergency-stop circuit. TRUE = healthy (e-stop not pressed), FALSE = e-stop pressed.
  - `Guard_Closed`: guard door switch. TRUE = door closed.
  - Stack light: `Lamp_Green`, `Lamp_Amber`, `Lamp_Red`.

## Execution

- The program runs cyclically every 10 ms. Every scan, the function block below is called once with fresh inputs, and its outputs go straight to the machine.
- React in the same scan wherever this spec says "immediately" or "in the same scan".
- The standard IEC 61131-3 function blocks (TON, TOF, TP, R_TRIG, F_TRIG, CTU, CTD, SR, RS, ...) and the OSCAT BASIC library are available. Do not give your own blocks or types the same names as those libraries.
- The compiler is STruC++ (IEC 61131-3 Structured Text).

## Required behaviour

### Modes

1. **Power-up**: the machine starts STOPPED with every output off except the amber lamp. A Start button that is already held down at power-up must not start the machine: the operator has to release it and press it again.
2. **STOPPED → RUNNING**: on a press of Start (rising edge), only if no fault is latched, Stop is not pressed, the e-stop is healthy and the guard is closed.
3. **RUNNING → STOPPED**: when Stop is pressed. The conveyor stops immediately and the pusher valve turns off. It stays stopped until Start is pressed again.

### Sorting

4. The program must measure every box at the height station (tall if `PE_High` was on at any time while `PE_Low` saw that box) and remember the result until that box reaches the pusher. Boxes never overtake each other.
5. When a **tall** box reaches the pusher (`PE_Pusher` turns on): stop the conveyor in the same scan, extend the pusher until `Pusher_Extended`, then retract until `Pusher_Retracted`, then restart the conveyor.
6. **Short** boxes pass the pusher without stopping and drop into lane A.
7. The conveyor must never run unless the pusher is fully retracted (`Pusher_Retracted` is on).
8. Tracking survives stops. After a Stop, an e-stop or a guard stop, and the reset and restart that follow, every box still on the belt must end up in the correct lane. If the machine stops while a tall box is at the pusher, the push must be completed after the restart, before the conveyor moves.

### Faults

Any fault latches: the conveyor and the pusher valve turn off **in the same scan**, the machine leaves RUNNING, the red lamp turns on and `Fault_Code` shows the fault. A latched fault stays until Reset is pressed. Reset is accepted only if the cause is gone (e-stop healthy, guard closed, pusher sensors plausible). After a reset the machine is STOPPED (amber) and needs a Start.

| Fault_Code | Fault | Condition |
|---|---|---|
| 1 | E-stop | `EStop_OK` is FALSE (at any time, in any mode) |
| 2 | Guard door | `Guard_Closed` is FALSE (at any time, in any mode) |
| 3 | Pusher timeout | `Pusher_Extended` not reached within 1.0 s of the extend command, or `Pusher_Retracted` not reached within 1.0 s of the retract command |
| 4 | Jam | `PE_Entry`, `PE_Low` or `PE_Pusher` stays blocked for more than 3 s while the conveyor is running (only count time while the conveyor runs) |
| 5 | Pusher sensor fault | `Pusher_Extended` and `Pusher_Retracted` both on for more than 100 ms |

- E-stop (1) takes priority over every other code. Otherwise keep the first fault that latched.
- After a jam, the operator removes the jammed box before pressing Reset.

### Stack light

- Green: RUNNING (including the short pauses while a box is pushed).
- Amber: STOPPED with no fault latched.
- Red: a fault is latched.
- Exactly one lamp is on at any time.

## Interface (fixed: do not change names or types)

```iecst
FUNCTION_BLOCK SorterControl
VAR_INPUT
    Start_PB : BOOL;          (* NO push button, TRUE while pressed *)
    Stop_PB : BOOL;           (* NC push button, FALSE while pressed *)
    Reset_PB : BOOL;          (* NO push button, TRUE while pressed *)
    EStop_OK : BOOL;          (* TRUE = e-stop circuit healthy *)
    Guard_Closed : BOOL;      (* TRUE = guard door closed *)
    PE_Entry : BOOL;          (* TRUE = box at 300 mm *)
    PE_Low : BOOL;            (* TRUE = box at the height station *)
    PE_High : BOOL;           (* TRUE = tall box at the height station *)
    PE_Pusher : BOOL;         (* TRUE = box at the pusher *)
    Pusher_Retracted : BOOL;  (* end sensor *)
    Pusher_Extended : BOOL;   (* end sensor *)
END_VAR
VAR_OUTPUT
    Conveyor_Run : BOOL;
    Pusher_Extend : BOOL;     (* solenoid valve, spring return *)
    Lamp_Green : BOOL;
    Lamp_Amber : BOOL;
    Lamp_Red : BOOL;
    Fault_Code : INT;         (* 0 = no fault, otherwise 1..5 as above *)
END_VAR
(* your internal variables and logic *)
END_FUNCTION_BLOCK
```

## What to hand in

One Structured Text code block containing `FUNCTION_BLOCK SorterControl` with exactly this interface, plus any helper types or function blocks it needs. No PROGRAM, CONFIGURATION or I/O mapping: the test bench calls the function block directly.
