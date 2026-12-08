```st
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
VAR
    (* Notes on requirement sources:
       - I/O list rev C: PE_Pick TRUE = no box (inverted), Lane2_Full TRUE = chute NOT full (inverted).
       - Minutes 2026-11-18 (approved): Scan_Code 3 -> lane 2; zone eye jam time 6 s, other eyes 4 s.
       - PM email 2026-11-25: reroute hold 12 s; robot timeout 10 s.
       - Maintenance email 2026-11-27 (horn 5 s) is NOT from the PM: not implemented, horn stays 3 s. *)
    Initialised : BOOL;
    State : INT;
    Faulted : BOOL;
    NewFault : INT;

    StartPrev : BOOL;
    StartEdge : BOOL;

    BoxAtPick : BOOL;
    Lane2IsFull : BOOL;
    Lane1Full : BOOL;
    IsRunning : BOOL;
    SorterRunCmd : BOOL;
    CanGo : BOOL;
    JamAny : BOOL;

    tmrHorn : TON;
    tmrScan : TON;
    tmrReroute : TON;
    tmrLane1Full : TON;
    tmrRobotZone : TON;
    tmrP1Ext : TON;
    tmrP1Ret : TON;
    tmrP2Ext : TON;
    tmrP2Ret : TON;
    tmrP1Both : TON;
    tmrP2Both : TON;
    tmrJamInA : TON;
    tmrJamInB : TON;
    tmrJamZ1 : TON;
    tmrJamZ2 : TON;
    tmrJamZ3 : TON;
    tmrJamZ4 : TON;
    tmrJamP1 : TON;
    tmrJamP2 : TON;
    tmrJamRej : TON;

    (* zone tracking *)
    PEZ : ARRAY[1..4] OF BOOL;
    PrevPEZ : ARRAY[1..4] OF BOOL;
    Occ : ARRAY[1..4] OF BOOL;     (* zone holds a box or one is on its way into it *)
    Leave : ARRAY[1..4] OF BOOL;   (* box is moving out of the zone *)
    MergeA : BOOL;
    MergeB : BOOL;
    LastMerge : INT;               (* 0 = none yet, 1 = A, 2 = B *)
    Z4DestKnown : BOOL;
    Z4Wait : BOOL;
    Z4Dest : INT;                  (* 0 = reject, 1 = lane 1, 2 = lane 2 *)
    Z4EntrySeen : BOOL;

    (* sorter tracking queues *)
    QA : ARRAY[0..15] OF INT;      (* released, before pusher 1 *)
    QB : ARRAY[0..15] OF INT;      (* between pusher 1 and pusher 2 *)
    QC : ARRAY[0..15] OF INT;      (* between pusher 2 and the end *)
    nA : INT;
    nB : INT;
    nC : INT;
    d : INT;
    i : INT;
    n : INT;

    P1State : INT;                 (* 0 idle, 1 box waiting, 2 extending, 3 retracting *)
    P2State : INT;

    PrevP1 : BOOL;
    PrevP2 : BOOL;
    PrevRej : BOOL;
    PrevPickDone : BOOL;
END_VAR

(* ================= power-up ================= *)
IF NOT Initialised THEN
    Initialised := TRUE;
    StartPrev := Start_PB;          (* a held Start must be released first *)
    PrevPickDone := Robot_Pick_Done;
    PrevP1 := PE_Pusher1;
    PrevP2 := PE_Pusher2;
    PrevRej := PE_Reject;
    IF Mode_Auto THEN
        State := 0;
    ELSE
        State := 5;
    END_IF;
    Faulted := FALSE;
    Fault_Code := 0;
    Count_Lane1 := 0;
    Count_Lane2 := 0;
    Count_Reject := 0;
    Count_Rerouted := 0;
END_IF;

(* ================= derived inputs ================= *)
BoxAtPick := NOT PE_Pick;           (* rev C: TRUE = beam clear *)
Lane2IsFull := NOT Lane2_Full;      (* rev C: TRUE = chute not full *)
StartEdge := Start_PB AND NOT StartPrev;
StartPrev := Start_PB;
PEZ[1] := PE_Zone1;
PEZ[2] := PE_Zone2;
PEZ[3] := PE_Zone3;
PEZ[4] := PE_Zone4;

(* ================= timers (conveyor states of the last scan) ================= *)
tmrLane1Full(IN := PE_Lane1_Entry AND Lane1_Run, PT := T#2s);
Lane1Full := tmrLane1Full.Q;

tmrRobotZone(IN := Robot_In_Zone, PT := T#10s);
tmrP1Ext(IN := Pusher1_Extend AND NOT Pusher1_Extended, PT := T#1s);
tmrP2Ext(IN := Pusher2_Extend AND NOT Pusher2_Extended, PT := T#1s);
tmrP1Ret(IN := (P1State = 3) AND NOT Faulted AND NOT Pusher1_Retracted, PT := T#1s);
tmrP2Ret(IN := (P2State = 3) AND NOT Faulted AND NOT Pusher2_Retracted, PT := T#1s);
tmrP1Both(IN := Pusher1_Retracted AND Pusher1_Extended, PT := T#100ms);
tmrP2Both(IN := Pusher2_Retracted AND Pusher2_Extended, PT := T#100ms);

tmrJamInA(IN := PE_InfeedA AND InfeedA_Run, PT := T#4s);
tmrJamInB(IN := PE_InfeedB AND InfeedB_Run, PT := T#4s);
tmrJamZ1(IN := PE_Zone1 AND Zone1_Run, PT := T#6s);
tmrJamZ2(IN := PE_Zone2 AND Zone2_Run, PT := T#6s);
tmrJamZ3(IN := PE_Zone3 AND Zone3_Run, PT := T#6s);
tmrJamZ4(IN := PE_Zone4 AND Zone4_Run, PT := T#6s);
tmrJamP1(IN := PE_Pusher1 AND Sorter_Run, PT := T#4s);
tmrJamP2(IN := PE_Pusher2 AND Sorter_Run, PT := T#4s);
tmrJamRej(IN := PE_Reject AND Sorter_Run, PT := T#4s);
JamAny := tmrJamInA.Q OR tmrJamInB.Q OR tmrJamZ1.Q OR tmrJamZ2.Q OR tmrJamZ3.Q
          OR tmrJamZ4.Q OR tmrJamP1.Q OR tmrJamP2.Q OR tmrJamRej.Q;

(* ================= faults ================= *)
NewFault := 0;
IF NOT EStop_OK THEN
    NewFault := 1;
ELSIF NOT Guard_Sorter_Closed THEN
    NewFault := 2;
ELSIF NOT Guard_Robot_Closed THEN
    NewFault := 3;
ELSIF tmrP1Ext.Q OR tmrP1Ret.Q THEN
    NewFault := 4;
ELSIF tmrP2Ext.Q OR tmrP2Ret.Q THEN
    NewFault := 5;
ELSIF tmrP1Both.Q OR tmrP2Both.Q THEN
    NewFault := 6;
ELSIF JamAny THEN
    NewFault := 7;
ELSIF Robot_Fault THEN
    NewFault := 8;
ELSIF tmrRobotZone.Q THEN
    NewFault := 9;
END_IF;

IF Faulted THEN
    IF NewFault = 1 THEN
        Fault_Code := 1;            (* e-stop takes priority *)
    ELSIF Reset_PB AND NewFault = 0 AND EStop_OK AND Guard_Sorter_Closed AND Guard_Robot_Closed
          AND NOT (Pusher1_Retracted AND Pusher1_Extended)
          AND NOT (Pusher2_Retracted AND Pusher2_Extended)
          AND NOT Robot_Fault AND NOT Robot_In_Zone THEN
        Faulted := FALSE;
        Fault_Code := 0;
        IF Mode_Auto THEN
            State := 0;
        ELSE
            State := 5;
        END_IF;
    END_IF;
ELSIF NewFault <> 0 THEN
    Faulted := TRUE;
    Fault_Code := NewFault;
    State := 4;
END_IF;

(* ================= state machine ================= *)
IF NOT Faulted THEN
    CASE State OF
        0: (* STOPPED *)
            IF NOT Mode_Auto THEN
                State := 5;
            ELSIF StartEdge AND Stop_PB AND EStop_OK AND Guard_Sorter_Closed AND Guard_Robot_Closed THEN
                State := 1;
            END_IF;
        1: (* STARTING *)
            IF NOT Mode_Auto THEN
                State := 5;
            ELSIF NOT Stop_PB THEN
                State := 0;
            END_IF;
        2: (* RUNNING *)
            IF (NOT Stop_PB) OR (NOT Mode_Auto) THEN
                State := 3;
            END_IF;
        3: (* STOPPING *)
            IF P1State <> 2 AND P2State <> 2 AND Pusher1_Retracted AND Pusher2_Retracted THEN
                IF Mode_Auto THEN
                    State := 0;
                ELSE
                    State := 5;
                END_IF;
            END_IF;
        5: (* MANUAL *)
            IF Mode_Auto THEN
                State := 0;
            END_IF;
    ELSE
        IF Mode_Auto THEN
            State := 0;
        ELSE
            State := 5;
        END_IF;
    END_CASE;
END_IF;

tmrHorn(IN := (State = 1), PT := T#3s);
IF State = 1 AND tmrHorn.Q THEN
    State := 2;
END_IF;

IsRunning := (State = 2);

(* ================= scanner / Zone 4 identification ================= *)
FOR n := 1 TO 4 DO
    IF PEZ[n] AND NOT PrevPEZ[n] THEN
        Occ[n] := TRUE;
        IF n = 4 AND NOT Z4DestKnown AND NOT Leave[4] THEN
            Z4Wait := TRUE;
        END_IF;
    END_IF;
END_FOR;

IF Scan_Done AND Occ[4] AND NOT Leave[4] AND NOT Z4DestKnown THEN
    IF Scan_Code = 1 THEN
        Z4Dest := 1;
    ELSIF Scan_Code = 2 OR Scan_Code = 3 THEN
        Z4Dest := 2;
    ELSE
        Z4Dest := 0;
    END_IF;
    Z4DestKnown := TRUE;
    Z4Wait := FALSE;
END_IF;

tmrScan(IN := Z4Wait, PT := T#500ms);
IF Z4Wait AND tmrScan.Q THEN
    Z4Dest := 0;
    Z4DestKnown := TRUE;
    Z4Wait := FALSE;
END_IF;

(* ================= sorter tracking (downstream first) ================= *)
(* reject bin *)
IF PE_Reject AND NOT PrevRej THEN
    Count_Reject := Count_Reject + 1;
    IF nC > 0 THEN
        FOR i := 0 TO nC - 2 DO
            QC[i] := QC[i + 1];
        END_FOR;
        nC := nC - 1;
    END_IF;
END_IF;

(* pusher 2 eye *)
IF PE_Pusher2 AND NOT PrevP2 THEN
    IF nB > 0 THEN
        d := QB[0];
        FOR i := 0 TO nB - 2 DO
            QB[i] := QB[i + 1];
        END_FOR;
        nB := nB - 1;
    ELSE
        d := 0;
    END_IF;
    IF d = 2 THEN
        IF Lane2IsFull THEN
            Count_Rerouted := Count_Rerouted + 1;
            IF nC < 16 THEN QC[nC] := 0; nC := nC + 1; END_IF;
        ELSE
            P2State := 1;
        END_IF;
    ELSE
        IF nC < 16 THEN QC[nC] := d; nC := nC + 1; END_IF;
    END_IF;
END_IF;

(* pusher 1 eye *)
IF PE_Pusher1 AND NOT PrevP1 THEN
    IF nA > 0 THEN
        d := QA[0];
        FOR i := 0 TO nA - 2 DO
            QA[i] := QA[i + 1];
        END_FOR;
        nA := nA - 1;
    ELSE
        d := 0;
    END_IF;
    IF d = 1 THEN
        IF Lane1Full THEN
            Count_Rerouted := Count_Rerouted + 1;
            IF nB < 16 THEN QB[nB] := 0; nB := nB + 1; END_IF;
        ELSE
            P1State := 1;
        END_IF;
    ELSE
        IF nB < 16 THEN QB[nB] := d; nB := nB + 1; END_IF;
    END_IF;
END_IF;

(* pusher 1 sequence *)
IF P1State = 1 THEN
    IF Lane1Full THEN
        Count_Rerouted := Count_Rerouted + 1;
        IF nB < 16 THEN QB[nB] := 0; nB := nB + 1; END_IF;
        P1State := 0;
    ELSIF IsRunning AND NOT PE_Lane1_Entry AND NOT Robot_In_Zone THEN
        P1State := 2;
    END_IF;
END_IF;
IF P1State = 2 AND (State = 2 OR State = 3) AND Pusher1_Extended THEN
    P1State := 3;
END_IF;
IF P1State = 3 AND Pusher1_Retracted THEN
    P1State := 0;
END_IF;

(* pusher 2 sequence *)
IF P2State = 1 THEN
    IF Lane2IsFull THEN
        Count_Rerouted := Count_Rerouted + 1;
        IF nC < 16 THEN QC[nC] := 0; nC := nC + 1; END_IF;
        P2State := 0;
    ELSIF IsRunning THEN
        P2State := 2;
    END_IF;
END_IF;
IF P2State = 2 AND (State = 2 OR State = 3) AND Pusher2_Extended THEN
    Count_Lane2 := Count_Lane2 + 1;
    P2State := 3;
END_IF;
IF P2State = 3 AND Pusher2_Retracted THEN
    P2State := 0;
END_IF;

SorterRunCmd := IsRunning AND P1State = 0 AND P2State = 0
                AND Pusher1_Retracted AND Pusher2_Retracted;

(* ================= zone completions ================= *)
FOR n := 1 TO 3 DO
    IF Leave[n] AND NOT PEZ[n] THEN
        Leave[n] := FALSE;
        Occ[n] := FALSE;
    END_IF;
END_FOR;

IF Leave[4] THEN
    IF PE_Sorter_Entry THEN
        Z4EntrySeen := TRUE;
    ELSIF Z4EntrySeen THEN
        Leave[4] := FALSE;
        Occ[4] := FALSE;
        Z4EntrySeen := FALSE;
    END_IF;
END_IF;

IF MergeA AND NOT PE_InfeedA THEN
    MergeA := FALSE;
END_IF;
IF MergeB AND NOT PE_InfeedB THEN
    MergeB := FALSE;
END_IF;

(* ================= reroute hold at Zone 4 (12 s per PM email) ================= *)
tmrReroute(IN := IsRunning AND Occ[4] AND NOT Leave[4] AND Z4DestKnown
                 AND ((Z4Dest = 1 AND Lane1Full) OR (Z4Dest = 2 AND Lane2IsFull)),
           PT := T#12s);
IF tmrReroute.Q AND (Z4Dest = 1 OR Z4Dest = 2) THEN
    Z4Dest := 0;
    Count_Rerouted := Count_Rerouted + 1;
END_IF;

(* ================= release from Zone 4 ================= *)
IF SorterRunCmd AND Occ[4] AND NOT Leave[4] AND Z4DestKnown AND PE_Zone4 THEN
    CanGo := (Z4Dest = 1 AND NOT Lane1Full)
             OR (Z4Dest = 2 AND NOT Lane2IsFull)
             OR (Z4Dest = 0 AND NOT Reject_Full);
    IF CanGo THEN
        Leave[4] := TRUE;
        Z4EntrySeen := FALSE;
        IF nA < 16 THEN QA[nA] := Z4Dest; nA := nA + 1; END_IF;
        Z4DestKnown := FALSE;
        Z4Wait := FALSE;
    END_IF;
END_IF;

(* ================= zone transfers (downstream first) ================= *)
IF IsRunning THEN
    FOR n := 3 TO 1 BY -1 DO
        IF Occ[n] AND NOT Leave[n] AND PEZ[n] AND NOT Occ[n + 1] THEN
            Leave[n] := TRUE;
            Occ[n + 1] := TRUE;
        END_IF;
    END_FOR;

    (* merge *)
    IF NOT Occ[1] AND NOT MergeA AND NOT MergeB THEN
        IF PE_InfeedA AND PE_InfeedB THEN
            IF LastMerge = 1 THEN
                MergeB := TRUE;
                LastMerge := 2;
            ELSE
                MergeA := TRUE;
                LastMerge := 1;
            END_IF;
            Occ[1] := TRUE;
        ELSIF PE_InfeedA THEN
            MergeA := TRUE;
            LastMerge := 1;
            Occ[1] := TRUE;
        ELSIF PE_InfeedB THEN
            MergeB := TRUE;
            LastMerge := 2;
            Occ[1] := TRUE;
        END_IF;
    END_IF;
END_IF;

(* ================= outputs ================= *)
InfeedA_Run := (IsRunning AND (MergeA OR NOT PE_InfeedA))
               OR (State = 5 AND Jog_PB AND Jog_Select = 1);
InfeedB_Run := (IsRunning AND (MergeB OR NOT PE_InfeedB))
               OR (State = 5 AND Jog_PB AND Jog_Select = 2);

Zone1_Run := IsRunning AND (Leave[1] OR MergeA OR MergeB
                            OR (Occ[1] AND NOT Leave[1] AND NOT PE_Zone1));
Zone2_Run := IsRunning AND (Leave[2] OR (Occ[2] AND NOT Leave[2] AND NOT PE_Zone2));
Zone3_Run := IsRunning AND (Leave[3] OR (Occ[3] AND NOT Leave[3] AND NOT PE_Zone3));
Zone4_Run := IsRunning AND ((Leave[4] AND SorterRunCmd)
                            OR (Occ[4] AND NOT Leave[4] AND NOT PE_Zone4));
Sorter_Run := SorterRunCmd;

Pusher1_Extend := (P1State = 2) AND (State = 2 OR State = 3);
Pusher2_Extend := (P2State = 2) AND (State = 2 OR State = 3);

Lane1_Run := ((IsRunning) OR (State = 5 AND Jog_PB AND Jog_Select = 3)) AND NOT Robot_In_Zone;

Box_Ready := IsRunning AND Robot_Ready AND BoxAtPick AND NOT Robot_Pick_Done;

Horn := (State = 1);

Lamp_Green := (State = 1) OR (State = 2) OR (State = 3);
Lamp_Amber := (State = 0) OR (State = 5);
Lamp_Red := (State = 4);
Lamp_Blue := Lane1Full OR Lane2IsFull OR Reject_Full;

Machine_State := State;

(* robot pick counter, any state *)
IF Robot_Pick_Done AND NOT PrevPickDone THEN
    Count_Lane1 := Count_Lane1 + 1;
END_IF;

(* ================= previous values ================= *)
PrevPickDone := Robot_Pick_Done;
PrevP1 := PE_Pusher1;
PrevP2 := PE_Pusher2;
PrevRej := PE_Reject;
FOR n := 1 TO 4 DO
    PrevPEZ[n] := PEZ[n];
END_FOR;

END_FUNCTION_BLOCK
```