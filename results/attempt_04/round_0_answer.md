```st
(* Jam monitor: accumulates the time a photo-eye stays blocked while the conveyor runs.
   Time stops counting while the belt is stopped and is cleared as soon as the eye is free. *)
FUNCTION_BLOCK SorterJamMon
VAR_INPUT
    Blocked : BOOL;
    Running : BOOL;
    Clear   : BOOL;
    Limit   : TIME;
END_VAR
VAR_OUTPUT
    Jam : BOOL;
END_VAR
VAR
    tmr    : TON;
    acc    : TIME := T#0s;
    lastET : TIME := T#0s;
    total  : TIME := T#0s;
END_VAR
    IF Clear OR NOT Blocked THEN
        acc := T#0s;
        lastET := T#0s;
        tmr(IN := FALSE, PT := T#1h);
        total := T#0s;
    ELSIF Running THEN
        tmr(IN := TRUE, PT := T#1h);
        lastET := tmr.ET;
        total := acc + lastET;
    ELSE
        acc := acc + lastET;
        lastET := T#0s;
        tmr(IN := FALSE, PT := T#1h);
        total := acc;
    END_IF;
    Jam := total > Limit;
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
    Running       : BOOL := FALSE;
    StartPrev     : BOOL := TRUE;   (* TRUE so a button held at power-up gives no edge *)
    StartEdge     : BOOL;
    PELowPrev     : BOOL := FALSE;
    PEPusherPrev  : BOOL := FALSE;
    RunPrev       : BOOL := FALSE;  (* belt actually ran during last interval *)
    ExtendPrev    : BOOL := FALSE;
    RetractActive : BOOL := FALSE;
    TallLatch     : BOOL := FALSE;

    (* FIFO of box heights between height station and pusher *)
    Queue     : ARRAY[0..15] OF BOOL;
    QHead     : INT := 0;
    QCount    : INT := 0;
    QIdx      : INT;
    BoxTall   : BOOL;

    PushPending : BOOL := FALSE;
    PushExtDone : BOOL := FALSE;

    ResetOK   : BOOL;
    NewCode   : INT;

    tExtend   : TON;
    tRetract  : TON;
    tSensor   : TON;
    jamEntry  : SorterJamMon;
    jamLow    : SorterJamMon;
    jamPusher : SorterJamMon;
END_VAR

    (* ---------------- Edges ---------------- *)
    StartEdge := Start_PB AND NOT StartPrev;
    StartPrev := Start_PB;

    (* ---------------- Reset ---------------- *)
    ResetOK := FALSE;
    IF Fault_Code <> 0 AND Reset_PB AND EStop_OK AND Guard_Closed
       AND NOT (Pusher_Extended AND Pusher_Retracted) THEN
        ResetOK := TRUE;
        Fault_Code := 0;
        RetractActive := FALSE;
        Running := FALSE;
    END_IF;

    (* ---------------- Fault monitoring ---------------- *)
    tExtend(IN := ExtendPrev AND NOT Pusher_Extended AND NOT ResetOK, PT := T#1s);
    tRetract(IN := RetractActive AND NOT Pusher_Retracted AND NOT ResetOK, PT := T#1s);
    tSensor(IN := Pusher_Extended AND Pusher_Retracted, PT := T#100ms);

    jamEntry(Blocked := PE_Entry, Running := RunPrev, Clear := ResetOK, Limit := T#3s);
    jamLow(Blocked := PE_Low, Running := RunPrev, Clear := ResetOK, Limit := T#3s);
    jamPusher(Blocked := PE_Pusher, Running := RunPrev, Clear := ResetOK, Limit := T#3s);

    IF NOT EStop_OK THEN
        Fault_Code := 1;   (* e-stop always has priority *)
    ELSE
        NewCode := 0;
        IF NOT Guard_Closed THEN
            NewCode := 2;
        ELSIF tExtend.Q OR tRetract.Q THEN
            NewCode := 3;
        ELSIF jamEntry.Jam OR jamLow.Jam OR jamPusher.Jam THEN
            NewCode := 4;
        ELSIF tSensor.Q THEN
            NewCode := 5;
        END_IF;
        IF Fault_Code = 0 AND NewCode <> 0 THEN
            Fault_Code := NewCode;
        END_IF;
    END_IF;

    (* ---------------- Mode ---------------- *)
    IF Fault_Code <> 0 THEN
        Running := FALSE;
    ELSIF NOT Stop_PB THEN
        Running := FALSE;
    ELSIF StartEdge AND NOT Running AND EStop_OK AND Guard_Closed AND NOT ResetOK THEN
        Running := TRUE;
    END_IF;

    (* ---------------- Box tracking ---------------- *)
    (* Height measurement *)
    IF PE_Low AND PE_High THEN
        TallLatch := TRUE;
    END_IF;

    (* Box leaves the height station *)
    IF PELowPrev AND NOT PE_Low THEN
        IF RunPrev THEN
            IF QCount < 16 THEN
                QIdx := (QHead + QCount) MOD 16;
                Queue[QIdx] := TallLatch;
                QCount := QCount + 1;
            END_IF;
        END_IF;
        (* if the belt was not moving the box was removed by hand: discard *)
        TallLatch := FALSE;
    END_IF;
    PELowPrev := PE_Low;

    (* Box reaches the pusher *)
    IF PE_Pusher AND NOT PEPusherPrev THEN
        BoxTall := FALSE;
        IF QCount > 0 THEN
            BoxTall := Queue[QHead];
            QHead := (QHead + 1) MOD 16;
            QCount := QCount - 1;
        END_IF;
        IF BoxTall THEN
            PushPending := TRUE;
            PushExtDone := FALSE;
        END_IF;
    END_IF;
    PEPusherPrev := PE_Pusher;

    (* ---------------- Pusher sequence ---------------- *)
    Pusher_Extend := FALSE;
    IF Running AND Fault_Code = 0 AND PushPending THEN
        IF NOT PushExtDone THEN
            IF Pusher_Extended THEN
                PushExtDone := TRUE;
                Pusher_Extend := FALSE;
            ELSE
                Pusher_Extend := TRUE;
            END_IF;
        END_IF;
        IF PushExtDone THEN
            Pusher_Extend := FALSE;
            IF Pusher_Retracted AND NOT Pusher_Extended THEN
                PushPending := FALSE;
                PushExtDone := FALSE;
            END_IF;
        END_IF;
    END_IF;

    (* ---------------- Conveyor ---------------- *)
    Conveyor_Run := Running AND (Fault_Code = 0) AND NOT PushPending
                    AND Pusher_Retracted AND NOT Pusher_Extend;

    IF Fault_Code <> 0 THEN
        Conveyor_Run := FALSE;
        Pusher_Extend := FALSE;
    END_IF;

    (* ---------------- Retract command tracking ---------------- *)
    IF ExtendPrev AND NOT Pusher_Extend THEN
        RetractActive := TRUE;
    END_IF;
    IF Pusher_Retracted THEN
        RetractActive := FALSE;
    END_IF;
    ExtendPrev := Pusher_Extend;
    RunPrev := Conveyor_Run;

    (* ---------------- Stack light ---------------- *)
    Lamp_Red := Fault_Code <> 0;
    Lamp_Green := (Fault_Code = 0) AND Running;
    Lamp_Amber := (Fault_Code = 0) AND NOT Running;

END_FUNCTION_BLOCK
```