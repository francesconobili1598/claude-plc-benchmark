```st
(* ======================================================================
   Box sorting station - SorterControl
   IEC 61131-3 Structured Text
   Scan time: 10 ms (timing is done by scan counting, 10 ms per scan)
   ====================================================================== *)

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
    (* constants *)
    CYCLE_MS        : DINT := 10;
    PUSH_TMO_MS     : DINT := 1000;
    JAM_TMO_MS      : DINT := 3000;
    SENS_TMO_MS     : DINT := 100;
    QUEUE_SIZE      : INT := 16;

    (* initialisation *)
    Initialized     : BOOL := FALSE;

    (* mode *)
    Running         : BOOL := FALSE;

    (* edge memories *)
    PrevStart       : BOOL := FALSE;
    PrevLow         : BOOL := FALSE;
    PrevPusherPE    : BOOL := FALSE;
    PrevEntry       : BOOL := FALSE;
    PrevBothSens    : BOOL := FALSE;
    StartRise       : BOOL := FALSE;
    LowFall         : BOOL := FALSE;
    PusherRise      : BOOL := FALSE;

    (* outputs of previous scan *)
    PrevRun         : BOOL := FALSE;
    PrevExtCmd      : BOOL := FALSE;
    PrevRetCmd      : BOOL := FALSE;

    (* height measurement *)
    TallAcc         : BOOL := FALSE;

    (* FIFO of box heights between height station and pusher *)
    Queue           : ARRAY[0..15] OF BOOL;
    QHead           : INT := 0;
    QCount          : INT := 0;
    QIdx            : INT := 0;
    PoppedTall      : BOOL := FALSE;

    (* push sequence *)
    PushPending     : BOOL := FALSE;
    PushStep        : INT := 0;    (* 0 idle, 1 extending, 2 retracting *)

    (* timing counters in ms *)
    ExtMs           : DINT := 0;
    RetMs           : DINT := 0;
    BothMs          : DINT := 0;
    JamEntryMs      : DINT := 0;
    JamLowMs        : DINT := 0;
    JamPusherMs     : DINT := 0;

    (* fault conditions *)
    FltEStop        : BOOL := FALSE;
    FltGuard        : BOOL := FALSE;
    FltTimeout      : BOOL := FALSE;
    FltJam          : BOOL := FALSE;
    FltSensor       : BOOL := FALSE;
    FaultLatched    : INT := 0;
    BothSens        : BOOL := FALSE;
END_VAR

(* ---------------- First scan ---------------- *)
IF NOT Initialized THEN
    Initialized  := TRUE;
    PrevStart    := Start_PB;      (* held Start at power-up is not an edge *)
    PrevLow      := PE_Low;
    PrevPusherPE := PE_Pusher;
    PrevEntry    := PE_Entry;
    PrevBothSens := FALSE;
    PrevRun      := FALSE;
    PrevExtCmd   := FALSE;
    PrevRetCmd   := FALSE;
    Running      := FALSE;
    FaultLatched := 0;
    PushPending  := FALSE;
    PushStep     := 0;
    QHead        := 0;
    QCount       := 0;
    TallAcc      := FALSE;
END_IF;

(* ---------------- Edge detection ---------------- *)
StartRise  := Start_PB AND NOT PrevStart;
LowFall    := PrevLow AND NOT PE_Low;
PusherRise := PE_Pusher AND NOT PrevPusherPE;

(* ---------------- Box tracking ---------------- *)
(* Boxes only move while the conveyor ran in the previous scan, so only
   accept sensor edges then (ignores manual removal, pusher rod, etc.) *)
IF LowFall AND PrevRun THEN
    IF QCount < QUEUE_SIZE THEN
        QIdx := (QHead + QCount) MOD QUEUE_SIZE;
        Queue[QIdx] := TallAcc;
        QCount := QCount + 1;
    END_IF;
END_IF;

(* height accumulator for the box currently at the height station *)
IF NOT PE_Low THEN
    TallAcc := FALSE;
ELSIF PE_High THEN
    TallAcc := TRUE;
END_IF;

IF PusherRise AND PrevRun THEN
    PoppedTall := FALSE;
    IF QCount > 0 THEN
        PoppedTall := Queue[QHead];
        QHead := (QHead + 1) MOD QUEUE_SIZE;
        QCount := QCount - 1;
    END_IF;
    IF PoppedTall THEN
        PushPending := TRUE;    (* conveyor stops in this very scan *)
    END_IF;
END_IF;

(* ---------------- Timing counters ---------------- *)
(* extend timeout: time since extend command, until extended *)
IF PrevExtCmd AND NOT Pusher_Extended THEN
    ExtMs := ExtMs + CYCLE_MS;
ELSE
    ExtMs := 0;
END_IF;

(* retract timeout: time since retract command, until retracted *)
IF PrevRetCmd AND NOT Pusher_Retracted THEN
    RetMs := RetMs + CYCLE_MS;
ELSE
    RetMs := 0;
END_IF;

(* both end sensors on *)
BothSens := Pusher_Extended AND Pusher_Retracted;
IF BothSens AND PrevBothSens THEN
    BothMs := BothMs + CYCLE_MS;
ELSE
    BothMs := 0;
END_IF;

(* jam: count only time while the conveyor runs *)
IF NOT PE_Entry THEN
    JamEntryMs := 0;
ELSIF PrevEntry AND PrevRun THEN
    JamEntryMs := JamEntryMs + CYCLE_MS;
END_IF;

IF NOT PE_Low THEN
    JamLowMs := 0;
ELSIF PrevLow AND PrevRun THEN
    JamLowMs := JamLowMs + CYCLE_MS;
END_IF;

IF NOT PE_Pusher THEN
    JamPusherMs := 0;
ELSIF PrevPusherPE AND PrevRun THEN
    JamPusherMs := JamPusherMs + CYCLE_MS;
END_IF;

(* ---------------- Fault detection ---------------- *)
FltEStop   := NOT EStop_OK;
FltGuard   := NOT Guard_Closed;
FltSensor  := BothMs > SENS_TMO_MS;
FltTimeout := (ExtMs > PUSH_TMO_MS) OR (RetMs > PUSH_TMO_MS);
FltJam     := (JamEntryMs > JAM_TMO_MS) OR (JamLowMs > JAM_TMO_MS)
              OR (JamPusherMs > JAM_TMO_MS);

IF FltEStop THEN
    FaultLatched := 1;                       (* e-stop has priority *)
ELSIF FaultLatched = 0 THEN
    IF FltGuard THEN
        FaultLatched := 2;
    ELSIF FltSensor THEN
        FaultLatched := 5;
    ELSIF FltTimeout THEN
        FaultLatched := 3;
    ELSIF FltJam THEN
        FaultLatched := 4;
    END_IF;
END_IF;

(* ---------------- Reset ---------------- *)
IF (FaultLatched <> 0) AND Reset_PB AND EStop_OK AND Guard_Closed
   AND NOT BothSens THEN
    FaultLatched := 0;
    Running      := FALSE;
    ExtMs        := 0;
    RetMs        := 0;
    BothMs       := 0;
    JamEntryMs   := 0;
    JamLowMs     := 0;
    JamPusherMs  := 0;
END_IF;

(* ---------------- Mode handling ---------------- *)
IF FaultLatched <> 0 THEN
    Running := FALSE;
ELSIF Running THEN
    IF NOT Stop_PB THEN
        Running := FALSE;
    END_IF;
ELSE
    IF StartRise AND Stop_PB AND EStop_OK AND Guard_Closed THEN
        Running := TRUE;
    END_IF;
END_IF;

(* ---------------- Push sequence ---------------- *)
IF PushStep = 0 THEN
    IF PushPending AND Running THEN
        PushStep := 1;
    END_IF;
END_IF;

IF PushStep = 1 THEN
    IF Pusher_Extended THEN
        PushStep := 2;
    END_IF;
END_IF;

IF PushStep = 2 THEN
    IF Pusher_Retracted AND NOT Pusher_Extended THEN
        PushStep := 0;
        PushPending := FALSE;
    END_IF;
END_IF;

(* ---------------- Outputs ---------------- *)
Conveyor_Run := Running AND (FaultLatched = 0) AND NOT PushPending
                AND (PushStep = 0) AND Pusher_Retracted;
Pusher_Extend := Running AND (FaultLatched = 0) AND (PushStep = 1);

Lamp_Red   := FaultLatched <> 0;
Lamp_Green := (FaultLatched = 0) AND Running;
Lamp_Amber := (FaultLatched = 0) AND NOT Running;
Fault_Code := FaultLatched;

(* ---------------- Memories for next scan ---------------- *)
PrevStart    := Start_PB;
PrevLow      := PE_Low;
PrevPusherPE := PE_Pusher;
PrevEntry    := PE_Entry;
PrevBothSens := BothSens;
PrevRun      := Conveyor_Run;
PrevExtCmd   := Pusher_Extend;
PrevRetCmd   := Running AND (FaultLatched = 0) AND (PushStep = 2);

END_FUNCTION_BLOCK
```