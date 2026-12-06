```st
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
VAR
    Initialised   : BOOL := FALSE;
    Running       : BOOL := FALSE;
    FaultLatched  : BOOL := FALSE;

    PrevStart     : BOOL := FALSE;
    PrevLow       : BOOL := FALSE;
    PrevPusher    : BOOL := FALSE;
    PrevExtendCmd : BOOL := FALSE;
    RanPrev       : BOOL := FALSE;
    StartEdge     : BOOL := FALSE;

    (* height measurement and tracking FIFO *)
    Measuring     : BOOL := FALSE;
    MeasTall      : BOOL := FALSE;
    Queue         : ARRAY[0..15] OF BOOL;
    QHead         : INT := 0;
    QCount        : INT := 0;
    QTail         : INT := 0;
    BoxTall       : BOOL := FALSE;

    (* push sequence *)
    PushPending   : BOOL := FALSE;
    RetractWatch  : BOOL := FALSE;

    (* timers *)
    ExtTO         : TON;
    RetTO         : TON;
    SensTO        : TON;
    ClockT        : TON;
    LastET        : TIME := T#0s;
    Dt            : TIME := T#0s;

    (* jam accumulators: blocked time while the conveyor runs *)
    AccEntry      : TIME := T#0s;
    AccLow        : TIME := T#0s;
    AccPusher     : TIME := T#0s;

    NewFault      : INT := 0;
END_VAR

(* ---------------- first scan ---------------- *)
IF NOT Initialised THEN
    PrevStart  := Start_PB;      (* held Start at power-up gives no edge *)
    PrevLow    := PE_Low;
    PrevPusher := PE_Pusher;
    Measuring  := PE_Low;
    MeasTall   := PE_Low AND PE_High;
    Running    := FALSE;
    FaultLatched := FALSE;
    Fault_Code := 0;
    Conveyor_Run := FALSE;
    Pusher_Extend := FALSE;
    PrevExtendCmd := FALSE;
    Initialised := TRUE;
END_IF;

(* conveyor state during the last cycle (what moved the boxes) *)
RanPrev := Conveyor_Run;

(* ---------------- time base ---------------- *)
ClockT(IN := TRUE, PT := T#20h);
Dt := ClockT.ET - LastET;
LastET := ClockT.ET;
IF ClockT.ET > T#10h THEN
    ClockT(IN := FALSE, PT := T#20h);
    ClockT(IN := TRUE, PT := T#20h);
    LastET := ClockT.ET;
END_IF;

(* ---------------- box tracking ---------------- *)
(* box arrives at the pusher: take its result from the FIFO head *)
IF PE_Pusher AND NOT PrevPusher THEN
    BoxTall := FALSE;
    IF QCount > 0 THEN
        BoxTall := Queue[QHead];
        QHead := (QHead + 1) MOD 16;
        QCount := QCount - 1;
    END_IF;
    IF BoxTall THEN
        PushPending := TRUE;
    END_IF;
END_IF;

(* height measurement *)
IF PE_Low AND NOT PrevLow THEN
    Measuring := TRUE;
    MeasTall := FALSE;
END_IF;
IF PE_Low AND Measuring AND PE_High THEN
    MeasTall := TRUE;
END_IF;
IF (NOT PE_Low) AND PrevLow THEN
    (* only a box carried away by the belt is stored; a box removed by hand is discarded *)
    IF Measuring AND RanPrev AND (QCount < 16) THEN
        QTail := (QHead + QCount) MOD 16;
        Queue[QTail] := MeasTall;
        QCount := QCount + 1;
    END_IF;
    Measuring := FALSE;
    MeasTall := FALSE;
END_IF;

(* ---------------- fault detection ---------------- *)
ExtTO(IN := Pusher_Extend AND NOT Pusher_Extended, PT := T#1s);
RetTO(IN := RetractWatch AND (NOT Pusher_Extend) AND (NOT Pusher_Retracted), PT := T#1s);
SensTO(IN := Pusher_Extended AND Pusher_Retracted, PT := T#100ms);

IF PE_Entry THEN
    IF RanPrev THEN AccEntry := AccEntry + Dt; END_IF;
ELSE
    AccEntry := T#0s;
END_IF;
IF PE_Low THEN
    IF RanPrev THEN AccLow := AccLow + Dt; END_IF;
ELSE
    AccLow := T#0s;
END_IF;
IF PE_Pusher THEN
    IF RanPrev THEN AccPusher := AccPusher + Dt; END_IF;
ELSE
    AccPusher := T#0s;
END_IF;

NewFault := 0;
IF NOT Guard_Closed THEN
    NewFault := 2;
ELSIF SensTO.Q THEN
    NewFault := 5;
ELSIF ExtTO.Q OR RetTO.Q THEN
    NewFault := 3;
ELSIF (AccEntry > T#3s) OR (AccLow > T#3s) OR (AccPusher > T#3s) THEN
    NewFault := 4;
END_IF;

IF NOT EStop_OK THEN
    FaultLatched := TRUE;
    Fault_Code := 1;
ELSIF (NewFault <> 0) AND NOT FaultLatched THEN
    FaultLatched := TRUE;
    Fault_Code := NewFault;
END_IF;

(* ---------------- fault reset ---------------- *)
IF FaultLatched AND Reset_PB AND (NewFault = 0) AND EStop_OK AND Guard_Closed
   AND NOT (Pusher_Extended AND Pusher_Retracted) THEN
    FaultLatched := FALSE;
    Fault_Code := 0;
    Running := FALSE;
    AccEntry := T#0s;
    AccLow := T#0s;
    AccPusher := T#0s;
ELSIF FaultLatched AND Reset_PB AND (Fault_Code = 4) AND EStop_OK AND Guard_Closed
   AND NOT (Pusher_Extended AND Pusher_Retracted) AND NOT SensTO.Q
   AND NOT ExtTO.Q AND NOT RetTO.Q THEN
    (* jam: operator has handled the box, accept reset *)
    FaultLatched := FALSE;
    Fault_Code := 0;
    Running := FALSE;
    AccEntry := T#0s;
    AccLow := T#0s;
    AccPusher := T#0s;
END_IF;

(* ---------------- mode handling ---------------- *)
StartEdge := Start_PB AND NOT PrevStart;

IF NOT Stop_PB THEN
    Running := FALSE;
ELSIF StartEdge AND (NOT FaultLatched) AND EStop_OK AND Guard_Closed THEN
    Running := TRUE;
END_IF;

IF FaultLatched THEN
    Running := FALSE;
END_IF;

(* ---------------- push sequence ---------------- *)
IF PushPending AND Pusher_Extended THEN
    PushPending := FALSE;    (* box pushed off, now retract *)
END_IF;

(* ---------------- outputs ---------------- *)
Pusher_Extend := Running AND (NOT FaultLatched) AND PushPending;

Conveyor_Run := Running AND (NOT FaultLatched) AND (NOT PushPending)
                AND Pusher_Retracted AND (NOT Pusher_Extended)
                AND (NOT Pusher_Extend);

(* retract supervision: starts when the valve is switched off *)
IF PrevExtendCmd AND NOT Pusher_Extend THEN
    RetractWatch := TRUE;
END_IF;
IF Pusher_Retracted OR Pusher_Extend THEN
    RetractWatch := FALSE;
END_IF;
PrevExtendCmd := Pusher_Extend;

Lamp_Red   := FaultLatched;
Lamp_Green := Running AND NOT FaultLatched;
Lamp_Amber := (NOT FaultLatched) AND (NOT Running);

(* ---------------- edge memories ---------------- *)
PrevStart  := Start_PB;
PrevLow    := PE_Low;
PrevPusher := PE_Pusher;

END_FUNCTION_BLOCK
```