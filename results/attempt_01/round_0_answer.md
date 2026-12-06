```st
(* Accumulates the time a photo-eye stays blocked while the belt runs.
   Time while the belt is stopped is not counted. Cleared when the beam clears. *)
FUNCTION_BLOCK SorterJamMonitor
VAR_INPUT
    Blocked    : BOOL;
    BeltMoving : BOOL;
    Clear      : BOOL;
    Limit      : TIME;
END_VAR
VAR_OUTPUT
    Jammed : BOOL;
END_VAR
VAR
    tRun   : TON;
    Cond   : BOOL;
    Acc    : TIME := T#0s;
    LastET : TIME := T#0s;
END_VAR
    Cond := Blocked AND BeltMoving AND NOT Clear;
    tRun(IN := Cond, PT := T#24h);
    IF Cond THEN
        LastET := tRun.ET;
    ELSE
        Acc := Acc + LastET;
        LastET := T#0s;
    END_IF;
    IF (NOT Blocked) OR Clear THEN
        Acc := T#0s;
        LastET := T#0s;
    END_IF;
    Jammed := (Acc + LastET) > Limit;
END_FUNCTION_BLOCK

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
    FirstScan   : BOOL := TRUE;
    Running     : BOOL := FALSE;
    FaultCode   : INT := 0;
    NewFault    : INT := 0;

    StartPrev   : BOOL := TRUE;   (* TRUE: a held Start at power-up gives no edge *)
    ResetPrev   : BOOL := TRUE;
    StartEdge   : BOOL;
    ResetEdge   : BOOL;

    (* tracking *)
    PrevLow     : BOOL;
    PrevPusher  : BOOL;
    MeasTall    : BOOL;
    Queue       : ARRAY[0..15] OF BOOL;
    QHead       : INT := 0;
    QCount      : INT := 0;
    QIdx        : INT;
    ArrTall     : BOOL;

    (* push sequence *)
    PushPending : BOOL := FALSE;
    PushPhase   : INT := 0;       (* 1 = extend, 2 = retract *)
    ExtCmdPrev  : BOOL := FALSE;
    RetCmdPrev  : BOOL := FALSE;
    ConvRunPrev : BOOL := FALSE;
    JamClear    : BOOL := FALSE;

    tExt        : TON;
    tRet        : TON;
    tSens       : TON;
    jamEntry    : SorterJamMonitor;
    jamLow      : SorterJamMonitor;
    jamPusher   : SorterJamMonitor;
END_VAR

    (* ---------- first scan initialisation ---------- *)
    IF FirstScan THEN
        PrevLow := PE_Low;
        PrevPusher := PE_Pusher;
        MeasTall := FALSE;
        FirstScan := FALSE;
    END_IF;

    (* ---------- edges of operator buttons ---------- *)
    StartEdge := Start_PB AND NOT StartPrev;
    StartPrev := Start_PB;
    ResetEdge := Reset_PB AND NOT ResetPrev;
    ResetPrev := Reset_PB;

    (* ---------- height measurement ---------- *)
    IF PE_Low THEN
        IF NOT PrevLow THEN
            MeasTall := PE_High;
        ELSIF PE_High THEN
            MeasTall := TRUE;
        END_IF;
    ELSIF PrevLow THEN
        (* box has left the height station: store result *)
        IF QCount < 16 THEN
            QIdx := (QHead + QCount) MOD 16;
            Queue[QIdx] := MeasTall;
            QCount := QCount + 1;
        END_IF;
        MeasTall := FALSE;
    END_IF;
    PrevLow := PE_Low;

    (* ---------- box arrives at the pusher ---------- *)
    IF PE_Pusher AND NOT PrevPusher THEN
        IF QCount > 0 THEN
            ArrTall := Queue[QHead];
            QHead := (QHead + 1) MOD 16;
            QCount := QCount - 1;
        ELSE
            ArrTall := FALSE;
        END_IF;
        IF ArrTall THEN
            PushPending := TRUE;
            PushPhase := 1;
        END_IF;
    END_IF;
    PrevPusher := PE_Pusher;

    (* ---------- fault detection ---------- *)
    tSens(IN := Pusher_Extended AND Pusher_Retracted, PT := T#100ms);
    tExt(IN := ExtCmdPrev, PT := T#1s);
    tRet(IN := RetCmdPrev, PT := T#1s);
    jamEntry(Blocked := PE_Entry, BeltMoving := ConvRunPrev, Clear := JamClear, Limit := T#3s);
    jamLow(Blocked := PE_Low, BeltMoving := ConvRunPrev, Clear := JamClear, Limit := T#3s);
    jamPusher(Blocked := PE_Pusher, BeltMoving := ConvRunPrev, Clear := JamClear, Limit := T#3s);
    JamClear := FALSE;

    NewFault := 0;
    IF NOT Guard_Closed THEN
        NewFault := 2;
    ELSIF (tExt.Q AND NOT Pusher_Extended) OR (tRet.Q AND NOT Pusher_Retracted) THEN
        NewFault := 3;
    ELSIF jamEntry.Jammed OR jamLow.Jammed OR jamPusher.Jammed THEN
        NewFault := 4;
    ELSIF tSens.Q THEN
        NewFault := 5;
    END_IF;

    IF NOT EStop_OK THEN
        FaultCode := 1;
    ELSIF (FaultCode = 0) AND (NewFault <> 0) THEN
        FaultCode := NewFault;
    END_IF;

    (* ---------- reset ---------- *)
    IF (FaultCode <> 0) AND (NewFault = 0) AND ResetEdge AND EStop_OK AND Guard_Closed
       AND NOT (Pusher_Extended AND Pusher_Retracted) THEN
        FaultCode := 0;
        Running := FALSE;
        JamClear := TRUE;
        jamEntry(Blocked := PE_Entry, BeltMoving := FALSE, Clear := TRUE, Limit := T#3s);
        jamLow(Blocked := PE_Low, BeltMoving := FALSE, Clear := TRUE, Limit := T#3s);
        jamPusher(Blocked := PE_Pusher, BeltMoving := FALSE, Clear := TRUE, Limit := T#3s);
        StartEdge := FALSE;
    END_IF;

    (* ---------- mode ---------- *)
    IF FaultCode <> 0 THEN
        Running := FALSE;
    ELSIF NOT Stop_PB THEN
        Running := FALSE;
    ELSIF StartEdge AND EStop_OK AND Guard_Closed THEN
        Running := TRUE;
    END_IF;

    (* ---------- push sequence ---------- *)
    IF Running AND PushPending THEN
        IF PushPhase = 1 THEN
            IF Pusher_Extended THEN
                PushPhase := 2;
            END_IF;
        END_IF;
        IF PushPhase = 2 THEN
            IF Pusher_Retracted AND NOT Pusher_Extended THEN
                PushPending := FALSE;
                PushPhase := 0;
            END_IF;
        END_IF;
    END_IF;

    (* ---------- outputs ---------- *)
    Pusher_Extend := Running AND (FaultCode = 0) AND PushPending AND (PushPhase = 1);
    Conveyor_Run := Running AND (FaultCode = 0) AND NOT PushPending
                    AND Pusher_Retracted AND NOT Pusher_Extend;

    ExtCmdPrev := Pusher_Extend;
    RetCmdPrev := Running AND (FaultCode = 0) AND PushPending AND (PushPhase = 2);
    ConvRunPrev := Conveyor_Run;

    Lamp_Red := FaultCode <> 0;
    Lamp_Green := (NOT Lamp_Red) AND Running;
    Lamp_Amber := (NOT Lamp_Red) AND NOT Running;
    Fault_Code := FaultCode;

END_FUNCTION_BLOCK
```