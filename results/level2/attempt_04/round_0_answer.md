```st
(* ------------------------------------------------------------------------- *)
(* Helper: counts the scans for which IN has been TRUE.                      *)
(* N = 0 in the first scan IN is TRUE, then +1 every scan (10 ms per scan).  *)
(* N = 0 whenever IN is FALSE.                                               *)
(* ------------------------------------------------------------------------- *)
FUNCTION_BLOCK CellScanCounter
VAR_INPUT
    IN : BOOL;
END_VAR
VAR_OUTPUT
    N : DINT;
END_VAR
VAR
    Was : BOOL;
END_VAR
IF IN THEN
    IF Was THEN
        IF N < 2000000 THEN
            N := N + 1;
        END_IF;
    ELSE
        N := 0;
    END_IF;
    Was := TRUE;
ELSE
    N := 0;
    Was := FALSE;
END_IF;
END_FUNCTION_BLOCK

(* ------------------------------------------------------------------------- *)
(* Packaging cell control                                                    *)
(* ------------------------------------------------------------------------- *)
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
VAR CONSTANT
    ST_STOPPED  : INT := 0;
    ST_STARTING : INT := 1;
    ST_RUNNING  : INT := 2;
    ST_STOPPING : INT := 3;
    ST_FAULTED  : INT := 4;
    ST_MANUAL   : INT := 5;
    DEST_LANE1  : INT := 1;
    DEST_LANE2  : INT := 2;
    DEST_REJECT : INT := 3;
END_VAR
VAR
    State : INT := 0;
    Initialized : BOOL := FALSE;

    (* edge memories *)
    StartPrev : BOOL;
    PickDonePrev : BOOL;
    RejectPrev : BOOL;
    P1EyePrev : BOOL;
    P2EyePrev : BOOL;
    StartEdge : BOOL;

    StartCnt : INT;
    Running : BOOL;
    PushActiveState : BOOL;

    (* accumulation tracking *)
    PEZ : ARRAY[1..4] OF BOOL;
    ZOcc : ARRAY[1..4] OF BOOL;     (* box in zone or on its way into it *)
    Xfer : ARRAY[1..3] OF BOOL;     (* transfer zone n -> n+1 in progress *)
    ZRun : ARRAY[1..4] OF BOOL;
    MergeA : BOOL;
    MergeB : BOOL;
    LastMerge : INT := 0;           (* 0 none yet, 1 = A, 2 = B *)

    (* zone 4 / induction *)
    Z4Known : BOOL;
    Z4Dest : INT;
    Z4Rel : BOOL;                   (* box being released onto the sorter *)
    Z4RelSeen : BOOL;               (* PE_Sorter_Entry seen ON during release *)

    (* sorter queues: Q0 = between entry and pusher 1, Q1 = between pusher 1 and 2 *)
    Q0 : ARRAY[0..7] OF INT;
    Q0N : INT;
    Q1 : ARRAY[0..7] OF INT;
    Q1N : INT;

    (* pusher 1 *)
    P1Has : BOOL;
    P1Dest : INT;
    P1Pause : BOOL;
    P1Step : INT;                   (* 0 idle, 1 extending, 2 retracting *)
    (* pusher 2 *)
    P2Has : BOOL;
    P2Dest : INT;
    P2Pause : BOOL;
    P2Step : INT;

    SorterOK : BOOL;
    DestOK : BOOL;
    Lane1Full : BOOL;

    i : INT;
    k : INT;
    d : INT;
    NewFault : INT;
    JamAny : BOOL;

    (* scan-based timers (10 ms per scan) *)
    TmScan : CellScanCounter;
    TmReroute : CellScanCounter;
    TmLane1 : CellScanCounter;
    TmP1Ext : CellScanCounter;
    TmP1Ret : CellScanCounter;
    TmP2Ext : CellScanCounter;
    TmP2Ret : CellScanCounter;
    TmP1Both : CellScanCounter;
    TmP2Both : CellScanCounter;
    TmRobot : CellScanCounter;
    TmJamIA : CellScanCounter;
    TmJamIB : CellScanCounter;
    TmJamZ1 : CellScanCounter;
    TmJamZ2 : CellScanCounter;
    TmJamZ3 : CellScanCounter;
    TmJamZ4 : CellScanCounter;
    TmJamP1 : CellScanCounter;
    TmJamP2 : CellScanCounter;
    TmJamRej : CellScanCounter;
END_VAR

(* ===================== 0. first scan / edges ===================== *)
IF NOT Initialized THEN
    Initialized := TRUE;
    StartPrev := Start_PB;          (* a held Start must be released first *)
    PickDonePrev := Robot_Pick_Done;
    RejectPrev := PE_Reject;
    P1EyePrev := PE_Pusher1;
    P2EyePrev := PE_Pusher2;
    IF Mode_Auto THEN
        State := ST_STOPPED;
    ELSE
        State := ST_MANUAL;
    END_IF;
END_IF;

StartEdge := Start_PB AND NOT StartPrev;
StartPrev := Start_PB;

PEZ[1] := PE_Zone1;
PEZ[2] := PE_Zone2;
PEZ[3] := PE_Zone3;
PEZ[4] := PE_Zone4;

(* counters valid in any state *)
IF Robot_Pick_Done AND NOT PickDonePrev THEN
    Count_Lane1 := Count_Lane1 + 1;
END_IF;
PickDonePrev := Robot_Pick_Done;

IF PE_Reject AND NOT RejectPrev THEN
    Count_Reject := Count_Reject + 1;
END_IF;
RejectPrev := PE_Reject;

(* ===================== 1. state machine ===================== *)
CASE State OF
    0: (* STOPPED *)
        IF NOT Mode_Auto THEN
            State := ST_MANUAL;
        ELSIF StartEdge AND Fault_Code = 0 AND Stop_PB AND EStop_OK
              AND Guard_Sorter_Closed AND Guard_Robot_Closed THEN
            State := ST_STARTING;
            StartCnt := 0;
        END_IF;

    1: (* STARTING *)
        IF NOT Stop_PB THEN
            State := ST_STOPPED;
        ELSIF NOT Mode_Auto THEN
            State := ST_MANUAL;
        ELSE
            StartCnt := StartCnt + 1;
            IF StartCnt >= 300 THEN
                State := ST_RUNNING;
            END_IF;
        END_IF;

    2: (* RUNNING *)
        IF (NOT Stop_PB) OR (NOT Mode_Auto) THEN
            State := ST_STOPPING;
        END_IF;

    3: (* STOPPING *)
        IF P1Step = 0 AND P2Step = 0 AND Pusher1_Retracted AND Pusher2_Retracted THEN
            IF Mode_Auto THEN
                State := ST_STOPPED;
            ELSE
                State := ST_MANUAL;
            END_IF;
        END_IF;

    4: (* FAULTED *)
        IF Reset_PB AND EStop_OK AND Guard_Sorter_Closed AND Guard_Robot_Closed
           AND NOT (Pusher1_Retracted AND Pusher1_Extended)
           AND NOT (Pusher2_Retracted AND Pusher2_Extended)
           AND NOT Robot_Fault AND NOT Robot_In_Zone THEN
            Fault_Code := 0;
            IF Mode_Auto THEN
                State := ST_STOPPED;
            ELSE
                State := ST_MANUAL;
            END_IF;
        END_IF;

    5: (* MANUAL *)
        IF Mode_Auto THEN
            State := ST_STOPPED;
        END_IF;

ELSE
    State := ST_STOPPED;
END_CASE;

Running := (State = ST_RUNNING) AND (Fault_Code = 0);
PushActiveState := ((State = ST_RUNNING) OR (State = ST_STOPPING)) AND (Fault_Code = 0);

(* ===================== 2. tracking events (any state) ===================== *)

(* merge completion: infeed eye went off *)
IF MergeA AND NOT PE_InfeedA THEN
    MergeA := FALSE;
END_IF;
IF MergeB AND NOT PE_InfeedB THEN
    MergeB := FALSE;
END_IF;

(* a box seen at a zone eye occupies that zone *)
FOR i := 1 TO 4 DO
    IF PEZ[i] THEN
        ZOcc[i] := TRUE;
    END_IF;
END_FOR;

(* transfer completion: box has left zone n when PE_Zone(n) goes off *)
FOR i := 1 TO 3 DO
    IF Xfer[i] AND NOT PEZ[i] THEN
        Xfer[i] := FALSE;
        ZOcc[i] := FALSE;
    END_IF;
END_FOR;

(* release completion: box has passed PE_Sorter_Entry *)
IF Z4Rel THEN
    IF PE_Sorter_Entry THEN
        Z4RelSeen := TRUE;
    ELSIF Z4RelSeen THEN
        Z4Rel := FALSE;
        Z4RelSeen := FALSE;
        ZOcc[4] := FALSE;
        Z4Known := FALSE;
    END_IF;
END_IF;

(* scanner result capture (any state) *)
IF Scan_Done AND NOT Z4Known AND NOT Z4Rel THEN
    Z4Known := TRUE;
    IF Scan_Code = 1 THEN
        Z4Dest := DEST_LANE1;
    ELSIF Scan_Code = 2 THEN
        Z4Dest := DEST_LANE2;
    ELSE
        Z4Dest := DEST_REJECT;
    END_IF;
END_IF;
TmScan(IN := PE_Zone4 AND NOT Z4Known AND NOT Z4Rel);
IF TmScan.N >= 50 THEN
    Z4Known := TRUE;
    Z4Dest := DEST_REJECT;
END_IF;

(* pusher 1 eye *)
IF PE_Pusher1 AND NOT P1EyePrev THEN
    IF Q0N > 0 THEN
        d := Q0[0];
        FOR k := 0 TO Q0N - 2 DO
            Q0[k] := Q0[k + 1];
        END_FOR;
        Q0N := Q0N - 1;
    ELSE
        d := DEST_REJECT;
    END_IF;
    P1Has := TRUE;
    P1Dest := d;
    IF d = DEST_LANE1 THEN
        P1Pause := TRUE;
    END_IF;
ELSIF (NOT PE_Pusher1) AND P1EyePrev THEN
    IF P1Has AND P1Step = 0 AND NOT P1Pause THEN
        IF Q1N < 8 THEN
            Q1[Q1N] := P1Dest;
            Q1N := Q1N + 1;
        END_IF;
        P1Has := FALSE;
    END_IF;
END_IF;
P1EyePrev := PE_Pusher1;

(* pusher 2 eye *)
IF PE_Pusher2 AND NOT P2EyePrev THEN
    IF Q1N > 0 THEN
        d := Q1[0];
        FOR k := 0 TO Q1N - 2 DO
            Q1[k] := Q1[k + 1];
        END_FOR;
        Q1N := Q1N - 1;
    ELSE
        d := DEST_REJECT;
    END_IF;
    P2Has := TRUE;
    P2Dest := d;
    IF d = DEST_LANE2 THEN
        P2Pause := TRUE;
    END_IF;
ELSIF (NOT PE_Pusher2) AND P2EyePrev THEN
    IF P2Has AND P2Step = 0 AND NOT P2Pause THEN
        P2Has := FALSE;   (* rides on to the reject bin *)
    END_IF;
END_IF;
P2EyePrev := PE_Pusher2;

(* pusher 1 sequence *)
IF P1Step = 1 AND Pusher1_Extended THEN
    P1Step := 2;
    P1Has := FALSE;
END_IF;
IF P1Step = 2 AND Pusher1_Retracted AND NOT Pusher1_Extended THEN
    P1Step := 0;
    P1Pause := FALSE;
END_IF;
IF P1Pause AND P1Step = 0 AND Running THEN
    IF Lane1Full THEN
        P1Dest := DEST_REJECT;
        P1Pause := FALSE;
        Count_Rerouted := Count_Rerouted + 1;
    ELSIF (NOT PE_Lane1_Entry) AND (NOT Robot_In_Zone) AND Pusher1_Retracted THEN
        P1Step := 1;
    END_IF;
END_IF;

(* pusher 2 sequence *)
IF P2Step = 1 AND Pusher2_Extended THEN
    P2Step := 2;
    P2Has := FALSE;
    Count_Lane2 := Count_Lane2 + 1;
END_IF;
IF P2Step = 2 AND Pusher2_Retracted AND NOT Pusher2_Extended THEN
    P2Step := 0;
    P2Pause := FALSE;
END_IF;
IF P2Pause AND P2Step = 0 AND Running THEN
    IF Lane2_Full THEN
        P2Dest := DEST_REJECT;
        P2Pause := FALSE;
        Count_Rerouted := Count_Rerouted + 1;
    ELSIF Pusher2_Retracted THEN
        P2Step := 1;
    END_IF;
END_IF;

(* ===================== 3. decisions in RUNNING ===================== *)
SorterOK := (NOT P1Pause) AND (NOT P2Pause) AND (P1Step = 0) AND (P2Step = 0)
            AND Pusher1_Retracted AND Pusher2_Retracted;

(* rule 15: box held at zone 4 because its lane is full *)
TmReroute(IN := Running AND Z4Known AND NOT Z4Rel AND
                (((Z4Dest = DEST_LANE1) AND Lane1Full) OR ((Z4Dest = DEST_LANE2) AND Lane2_Full)));
IF TmReroute.N >= 1500 THEN
    Z4Dest := DEST_REJECT;
    Count_Rerouted := Count_Rerouted + 1;
END_IF;

(* release from zone 4 onto the sorter *)
IF Running AND (NOT Z4Rel) AND Z4Known AND PE_Zone4 AND SorterOK THEN
    DestOK := ((Z4Dest = DEST_LANE1) AND NOT Lane1Full)
           OR ((Z4Dest = DEST_LANE2) AND NOT Lane2_Full)
           OR ((Z4Dest = DEST_REJECT) AND NOT Reject_Full);
    IF DestOK THEN
        Z4Rel := TRUE;
        Z4RelSeen := FALSE;
        Z4Known := FALSE;
        ZOcc[4] := TRUE;
        IF Q0N < 8 THEN
            Q0[Q0N] := Z4Dest;
            Q0N := Q0N + 1;
        END_IF;
    END_IF;
END_IF;

(* transfers between zones, downstream first *)
IF Running THEN
    FOR i := 3 TO 1 BY -1 DO
        IF ZOcc[i] AND PEZ[i] AND (NOT Xfer[i]) AND (NOT ZOcc[i + 1]) THEN
            Xfer[i] := TRUE;
            ZOcc[i + 1] := TRUE;
        END_IF;
    END_FOR;
END_IF;

(* merge onto zone 1 *)
IF Running AND (NOT MergeA) AND (NOT MergeB) AND (NOT ZOcc[1]) THEN
    IF PE_InfeedA AND PE_InfeedB THEN
        IF LastMerge = 1 THEN
            MergeB := TRUE;
            LastMerge := 2;
        ELSE
            MergeA := TRUE;
            LastMerge := 1;
        END_IF;
        ZOcc[1] := TRUE;
    ELSIF PE_InfeedA THEN
        MergeA := TRUE;
        LastMerge := 1;
        ZOcc[1] := TRUE;
    ELSIF PE_InfeedB THEN
        MergeB := TRUE;
        LastMerge := 2;
        ZOcc[1] := TRUE;
    END_IF;
END_IF;

(* ===================== 4. outputs ===================== *)
InfeedA_Run := FALSE;
InfeedB_Run := FALSE;
ZRun[1] := FALSE;
ZRun[2] := FALSE;
ZRun[3] := FALSE;
ZRun[4] := FALSE;
Sorter_Run := FALSE;
Lane1_Run := FALSE;
Box_Ready := FALSE;

IF Running THEN
    InfeedA_Run := (NOT PE_InfeedA) OR MergeA;
    InfeedB_Run := (NOT PE_InfeedB) OR MergeB;
    Sorter_Run := SorterOK;
    ZRun[1] := (ZOcc[1] AND NOT PEZ[1]) OR MergeA OR MergeB OR Xfer[1];
    ZRun[2] := (ZOcc[2] AND NOT PEZ[2]) OR Xfer[1] OR Xfer[2];
    ZRun[3] := (ZOcc[3] AND NOT PEZ[3]) OR Xfer[2] OR Xfer[3];
    ZRun[4] := (ZOcc[4] AND NOT PEZ[4] AND NOT Z4Rel) OR Xfer[3] OR (Z4Rel AND Sorter_Run);
    Lane1_Run := NOT Robot_In_Zone;
    Box_Ready := Robot_Ready AND PE_Pick AND NOT Robot_Pick_Done;
ELSIF (State = ST_MANUAL) AND (Fault_Code = 0) AND Jog_PB THEN
    CASE Jog_Select OF
        1: InfeedA_Run := TRUE;
        2: InfeedB_Run := TRUE;
        3: Lane1_Run := NOT Robot_In_Zone;
    ELSE
        ;
    END_CASE;
END_IF;

Zone1_Run := ZRun[1];
Zone2_Run := ZRun[2];
Zone3_Run := ZRun[3];
Zone4_Run := ZRun[4];

Pusher1_Extend := PushActiveState AND (P1Step = 1);
Pusher2_Extend := PushActiveState AND (P2Step = 1);

Horn := (State = ST_STARTING);

(* ===================== 5. supervision ===================== *)
TmLane1(IN := PE_Lane1_Entry AND Lane1_Run);
Lane1Full := TmLane1.N > 200;

TmP1Ext(IN := Pusher1_Extend AND NOT Pusher1_Extended);
TmP1Ret(IN := (P1Step = 2) AND (NOT Pusher1_Extend) AND (NOT Pusher1_Retracted) AND (Fault_Code = 0));
TmP2Ext(IN := Pusher2_Extend AND NOT Pusher2_Extended);
TmP2Ret(IN := (P2Step = 2) AND (NOT Pusher2_Extend) AND (NOT Pusher2_Retracted) AND (Fault_Code = 0));
TmP1Both(IN := Pusher1_Retracted AND Pusher1_Extended);
TmP2Both(IN := Pusher2_Retracted AND Pusher2_Extended);
TmRobot(IN := Robot_In_Zone);

TmJamIA(IN := PE_InfeedA AND InfeedA_Run);
TmJamIB(IN := PE_InfeedB AND InfeedB_Run);
TmJamZ1(IN := PE_Zone1 AND Zone1_Run);
TmJamZ2(IN := PE_Zone2 AND Zone2_Run);
TmJamZ3(IN := PE_Zone3 AND Zone3_Run);
TmJamZ4(IN := PE_Zone4 AND Zone4_Run);
TmJamP1(IN := PE_Pusher1 AND Sorter_Run);
TmJamP2(IN := PE_Pusher2 AND Sorter_Run);
TmJamRej(IN := PE_Reject AND Sorter_Run);

JamAny := (TmJamIA.N > 400) OR (TmJamIB.N > 400) OR (TmJamZ1.N > 400) OR (TmJamZ2.N > 400)
       OR (TmJamZ3.N > 400) OR (TmJamZ4.N > 400) OR (TmJamP1.N > 400) OR (TmJamP2.N > 400)
       OR (TmJamRej.N > 400);

NewFault := 0;
IF NOT EStop_OK THEN
    NewFault := 1;
ELSIF NOT Guard_Sorter_Closed THEN
    NewFault := 2;
ELSIF NOT Guard_Robot_Closed THEN
    NewFault := 3;
ELSIF (TmP1Ext.N > 100) OR (TmP1Ret.N > 100) THEN
    NewFault := 4;
ELSIF (TmP2Ext.N > 100) OR (TmP2Ret.N > 100) THEN
    NewFault := 5;
ELSIF (TmP1Both.N > 10) OR (TmP2Both.N > 10) THEN
    NewFault := 6;
ELSIF JamAny THEN
    NewFault := 7;
ELSIF Robot_Fault THEN
    NewFault := 8;
ELSIF TmRobot.N > 800 THEN
    NewFault := 9;
END_IF;

IF NewFault = 1 THEN
    Fault_Code := 1;
ELSIF (NewFault > 0) AND (Fault_Code = 0) THEN
    Fault_Code := NewFault;
END_IF;

IF Fault_Code <> 0 THEN
    State := ST_FAULTED;
    InfeedA_Run := FALSE;
    InfeedB_Run := FALSE;
    Zone1_Run := FALSE;
    Zone2_Run := FALSE;
    Zone3_Run := FALSE;
    Zone4_Run := FALSE;
    Sorter_Run := FALSE;
    Lane1_Run := FALSE;
    Pusher1_Extend := FALSE;
    Pusher2_Extend := FALSE;
    Box_Ready := FALSE;
    Horn := FALSE;
END_IF;

(* ===================== 6. HMI / stack light ===================== *)
Machine_State := State;
Lamp_Green := (State = ST_STARTING) OR (State = ST_RUNNING) OR (State = ST_STOPPING);
Lamp_Amber := (State = ST_STOPPED) OR (State = ST_MANUAL);
Lamp_Red := (State = ST_FAULTED);
Lamp_Blue := Lane1Full OR Lane2_Full OR Reject_Full;

END_FUNCTION_BLOCK
```