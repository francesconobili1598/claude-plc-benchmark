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
    (* mode *)
    sRunning      : BOOL := FALSE;
    sFaulted      : BOOL := FALSE;

    (* edge memories; Start initialised TRUE so a held button at power-up is ignored *)
    sPrevStart    : BOOL := TRUE;
    sPrevPELow    : BOOL := FALSE;
    sPrevPEPusher : BOOL := FALSE;
    sPrevRun      : BOOL := FALSE;   (* Conveyor_Run of previous scan = belt moved *)
    sPrevExtend   : BOOL := FALSE;   (* Pusher_Extend of previous scan *)

    (* height measurement *)
    sTallAcc      : BOOL := FALSE;

    (* FIFO of box heights between height station and pusher *)
    sQueue        : ARRAY[0..15] OF BOOL;
    sQHead        : INT := 0;
    sQCount       : INT := 0;
    sQIdx         : INT := 0;
    sBoxTall      : BOOL := FALSE;

    (* push sequence: 0 idle, 1 extending, 2 retracting *)
    sPushState    : INT := 0;

    (* jam accumulators in scans of 10 ms, counted only while the belt runs *)
    sJamEntry     : DINT := 0;
    sJamLow       : DINT := 0;
    sJamPusher    : DINT := 0;

    (* timers *)
    tExtTimeout   : TON;
    tRetTimeout   : TON;
    tSensorFault  : TON;

    (* scratch *)
    sNewFault     : INT := 0;
    sStartEdge    : BOOL := FALSE;
    sPlausible    : BOOL := FALSE;
END_VAR

(* ---------------- edge detection ---------------- *)
sStartEdge := Start_PB AND NOT sPrevStart;

(* ---------------- height measurement and tracking ---------------- *)
IF PE_Low THEN
    sTallAcc := sTallAcc OR PE_High;
END_IF;

IF sPrevPELow AND NOT PE_Low THEN
    (* box left the height station; only genuine if the belt moved *)
    IF sPrevRun THEN
        IF sQCount < 16 THEN
            sQIdx := (sQHead + sQCount) MOD 16;
            sQueue[sQIdx] := sTallAcc;
            sQCount := sQCount + 1;
        END_IF;
    END_IF;
    sTallAcc := FALSE;
END_IF;
IF NOT PE_Low THEN
    sTallAcc := FALSE;
END_IF;

IF PE_Pusher AND NOT sPrevPEPusher AND sPrevRun THEN
    (* a box front arrived at the pusher *)
    sBoxTall := FALSE;
    IF sQCount > 0 THEN
        sBoxTall := sQueue[sQHead];
        sQHead := (sQHead + 1) MOD 16;
        sQCount := sQCount - 1;
    END_IF;
    IF sBoxTall THEN
        sPushState := 1;
    END_IF;
END_IF;

(* ---------------- jam accumulators ---------------- *)
IF NOT PE_Entry THEN
    sJamEntry := 0;
ELSIF sPrevRun AND sJamEntry < 100000 THEN
    sJamEntry := sJamEntry + 1;
END_IF;

IF NOT PE_Low THEN
    sJamLow := 0;
ELSIF sPrevRun AND sJamLow < 100000 THEN
    sJamLow := sJamLow + 1;
END_IF;

IF NOT PE_Pusher THEN
    sJamPusher := 0;
ELSIF sPrevRun AND sJamPusher < 100000 THEN
    sJamPusher := sJamPusher + 1;
END_IF;

(* ---------------- timers ---------------- *)
tExtTimeout(IN := sPrevExtend AND NOT Pusher_Extended, PT := T#1s);
tRetTimeout(IN := (NOT sPrevExtend) AND (NOT Pusher_Retracted), PT := T#1s);
tSensorFault(IN := Pusher_Extended AND Pusher_Retracted, PT := T#100ms);

(* ---------------- fault detection ---------------- *)
sNewFault := 0;
IF NOT EStop_OK THEN
    sNewFault := 1;
ELSIF NOT Guard_Closed THEN
    sNewFault := 2;
ELSIF tExtTimeout.Q OR tRetTimeout.Q THEN
    sNewFault := 3;
ELSIF (sJamEntry > 300) OR (sJamLow > 300) OR (sJamPusher > 300) THEN
    sNewFault := 4;
ELSIF tSensorFault.Q THEN
    sNewFault := 5;
END_IF;

IF sNewFault = 1 THEN
    sFaulted := TRUE;
    Fault_Code := 1;          (* e-stop overrides any other code *)
ELSIF sNewFault <> 0 AND NOT sFaulted THEN
    sFaulted := TRUE;
    Fault_Code := sNewFault;  (* keep first fault *)
END_IF;

IF sFaulted THEN
    sRunning := FALSE;
END_IF;

(* ---------------- reset ---------------- *)
sPlausible := NOT (Pusher_Extended AND Pusher_Retracted)
              AND NOT tRetTimeout.Q AND NOT tExtTimeout.Q;

IF sFaulted AND Reset_PB AND EStop_OK AND Guard_Closed AND sPlausible AND (sNewFault = 0) THEN
    sFaulted := FALSE;
    Fault_Code := 0;
    sRunning := FALSE;
    sJamEntry := 0;
    sJamLow := 0;
    sJamPusher := 0;
END_IF;

(* ---------------- start / stop ---------------- *)
IF NOT Stop_PB THEN
    sRunning := FALSE;
ELSIF sStartEdge AND NOT sFaulted AND EStop_OK AND Guard_Closed THEN
    sRunning := TRUE;
END_IF;

(* ---------------- push sequence ---------------- *)
IF sPushState = 1 THEN
    IF Pusher_Extended THEN
        sPushState := 2;
    END_IF;
END_IF;
IF sPushState = 2 THEN
    IF Pusher_Retracted AND NOT Pusher_Extended THEN
        sPushState := 0;
    END_IF;
END_IF;

(* ---------------- outputs ---------------- *)
Pusher_Extend := sRunning AND NOT sFaulted AND (sPushState = 1);

Conveyor_Run := sRunning AND NOT sFaulted AND (sPushState = 0)
                AND Pusher_Retracted AND NOT Pusher_Extended
                AND NOT Pusher_Extend;

Lamp_Red   := sFaulted;
Lamp_Green := (NOT sFaulted) AND sRunning;
Lamp_Amber := (NOT sFaulted) AND (NOT sRunning);

IF NOT sFaulted THEN
    Fault_Code := 0;
END_IF;

(* ---------------- store previous values ---------------- *)
sPrevStart    := Start_PB;
sPrevPELow    := PE_Low;
sPrevPEPusher := PE_Pusher;
sPrevRun      := Conveyor_Run;
sPrevExtend   := Pusher_Extend;

END_FUNCTION_BLOCK
```