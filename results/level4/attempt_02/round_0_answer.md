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
    (* Requirements basis: URS v1.2, I/O list rev C (PE_Pick and Lane2_Full wired NC),
       pre-FAT minutes 2026-11-18 (code 3 -> lane 2, zone jam 6 s),
       PM email 2026-11-25 (reroute hold 12 s, robot timeout 10 s).
       Maintenance request (horn 5 s) is not from the PM: horn stays 3 s. *)
    State : INT := 0;
    Initialised : BOOL := FALSE;
    ToManual : BOOL := FALSE;

    (* edge memories *)
    StartPrev : BOOL;
    ResetPrev : BOOL;
    PickDonePrev : BOOL;
    RejPrev : BOOL;
    P1EyePrev : BOOL;
    P2EyePrev : BOOL;
    StartEdge : BOOL;
    ResetEdge : BOOL;
    RejEdge : BOOL;
    P1EyeEdge : BOOL;
    P2EyeEdge : BOOL;

    (* physical conditions *)
    BoxAtPick : BOOL;
    Lane2IsFull : BOOL;
    Lane1Full : BOOL := FALSE;

    Run : BOOL;
    Stopping : BOOL;
    JogOK : BOOL;
    SorterOK : BOOL;
    DestOK : BOOL;
    HeldFull : BOOL;
    NewFault : INT;
    ResetOK : BOOL;
    P1Cmd : BOOL;
    P2Cmd : BOOL;

    (* accumulation tracking *)
    Occ : ARRAY[1..4] OF BOOL;
    Tr : ARRAY[1..3] OF BOOL;
    PEZ : ARRAY[1..4] OF BOOL;
    MergeA : BOOL := FALSE;
    MergeB : BOOL := FALSE;
    LastWasA : BOOL := FALSE;
    Rel4 : BOOL := FALSE;
    SESeen : BOOL := FALSE;
    Z4Known : BOOL := FALSE;
    Z4Dest : INT := 0;          (* 1 = lane 1, 2 = lane 2, 3 = reject bin *)

    (* sorter queue, oldest first
       stage 0: before pusher 1, 1: held at pusher 1, 2: between pushers,
       3: held at pusher 2, 4: on the way to the reject bin *)
    QDest : ARRAY[1..8] OF INT;
    QStage : ARRAY[1..8] OF INT;
    QN : INT := 0;
    idx : INT;
    i : INT;
    n : INT;

    P1State : INT := 0;         (* 0 idle, 1 box held, 2 extending, 3 retracting *)
    P2State : INT := 0;

    (* timers *)
    tStart : TON;
    tScan : TON;
    tReroute : TON;
    tLane1Full : TON;
    tP1Ext : TON;
    tP1Ret : TON;
    tP1Both : TON;
    tP2Ext : TON;
    tP2Ret : TON;
    tP2Both : TON;
    tJamInA : TON;
    tJamInB : TON;
    tJamZ1 : TON;
    tJamZ2 : TON;
    tJamZ3 : TON;
    tJamZ4 : TON;
    tJamP1 : TON;
    tJamP2 : TON;
    tJamRej : TON;
    tRobot : TON;
END_VAR

(* ---------------- first scan ---------------- *)
IF NOT Initialised THEN
    Initialised := TRUE;
    StartPrev := Start_PB;
    ResetPrev := Reset_PB;
    PickDonePrev := Robot_Pick_Done;
    RejPrev := PE_Reject;
    P1EyePrev := PE_Pusher1;
    P2EyePrev := PE_Pusher2;
    IF Mode_Auto THEN
        State := 0;
    ELSE
        State := 5;
    END_IF;
END_IF;

(* ---------------- edges ---------------- *)
StartEdge := Start_PB AND NOT StartPrev;
StartPrev := Start_PB;
ResetEdge := Reset_PB AND NOT ResetPrev;
ResetPrev := Reset_PB;
RejEdge := PE_Reject AND NOT RejPrev;
RejPrev := PE_Reject;
P1EyeEdge := PE_Pusher1 AND NOT P1EyePrev;
P1EyePrev := PE_Pusher1;
P2EyeEdge := PE_Pusher2 AND NOT P2EyePrev;
P2EyePrev := PE_Pusher2;

(* ---------------- physical conditions (I/O rev C) ---------------- *)
BoxAtPick := NOT PE_Pick;        (* dark-on, NC: TRUE = beam clear = no box *)
Lane2IsFull := NOT Lane2_Full;   (* NC: TRUE = chute not full *)

(* ---------------- counters ---------------- *)
IF Robot_Pick_Done AND NOT PickDonePrev THEN
    Count_Lane1 := Count_Lane1 + 1;
END_IF;
PickDonePrev := Robot_Pick_Done;
IF RejEdge THEN
    Count_Reject := Count_Reject + 1;
END_IF;

(* ---------------- fault timers (previous scan outputs) ---------------- *)
tP1Ext(IN := Pusher1_Extend AND NOT Pusher1_Extended, PT := T#1S);
tP1Ret(IN := (P1State = 3) AND NOT Pusher1_Extend AND NOT Pusher1_Retracted, PT := T#1S);
tP1Both(IN := Pusher1_Retracted AND Pusher1_Extended, PT := T#100MS);
tP2Ext(IN := Pusher2_Extend AND NOT Pusher2_Extended, PT := T#1S);
tP2Ret(IN := (P2State = 3) AND NOT Pusher2_Extend AND NOT Pusher2_Retracted, PT := T#1S);
tP2Both(IN := Pusher2_Retracted AND Pusher2_Extended, PT := T#100MS);
tJamInA(IN := PE_InfeedA AND InfeedA_Run, PT := T#4S);
tJamInB(IN := PE_InfeedB AND InfeedB_Run, PT := T#4S);
tJamZ1(IN := PE_Zone1 AND Zone1_Run, PT := T#6S);
tJamZ2(IN := PE_Zone2 AND Zone2_Run, PT := T#6S);
tJamZ3(IN := PE_Zone3 AND Zone3_Run, PT := T#6S);
tJamZ4(IN := PE_Zone4 AND Zone4_Run, PT := T#6S);
tJamP1(IN := PE_Pusher1 AND Sorter_Run, PT := T#4S);
tJamP2(IN := PE_Pusher2 AND Sorter_Run, PT := T#4S);
tJamRej(IN := PE_Reject AND Sorter_Run, PT := T#4S);
tRobot(IN := Robot_In_Zone, PT := T#10S);

(* ---------------- reset ---------------- *)
IF State = 4 AND ResetEdge THEN
    ResetOK := EStop_OK AND Guard_Sorter_Closed AND Guard_Robot_Closed
               AND NOT (Pusher1_Retracted AND Pusher1_Extended)
               AND NOT (Pusher2_Retracted AND Pusher2_Extended)
               AND NOT Robot_Fault AND NOT Robot_In_Zone;
    IF ResetOK THEN
        Fault_Code := 0;
        ToManual := FALSE;
        IF Mode_Auto THEN
            State := 0;
        ELSE
            State := 5;
        END_IF;
    END_IF;
END_IF;

(* ---------------- fault detection ---------------- *)
NewFault := 0;
IF NOT EStop_OK THEN
    NewFault := 1;
ELSIF NOT Guard_Sorter_Closed THEN
    NewFault := 2;
ELSIF NOT Guard_Robot_Closed THEN
    NewFault := 3;
ELSIF tP1Ext.Q OR tP1Ret.Q THEN
    NewFault := 4;
ELSIF tP2Ext.Q OR tP2Ret.Q THEN
    NewFault := 5;
ELSIF tP1Both.Q OR tP2Both.Q THEN
    NewFault := 6;
ELSIF tJamInA.Q OR tJamInB.Q OR tJamZ1.Q OR tJamZ2.Q OR tJamZ3.Q OR tJamZ4.Q
      OR tJamP1.Q OR tJamP2.Q OR tJamRej.Q THEN
    NewFault := 7;
ELSIF Robot_Fault THEN
    NewFault := 8;
ELSIF tRobot.Q THEN
    NewFault := 9;
END_IF;

IF NewFault = 1 THEN
    Fault_Code := 1;
    State := 4;
ELSIF NewFault <> 0 AND State <> 4 THEN
    Fault_Code := NewFault;
    State := 4;
END_IF;

(* ---------------- state machine ---------------- *)
CASE State OF
    0: (* STOPPED *)
        IF NOT Mode_Auto THEN
            State := 5;
        ELSIF StartEdge AND Stop_PB AND EStop_OK AND Guard_Sorter_Closed
              AND Guard_Robot_Closed AND Fault_Code = 0 THEN
            State := 1;
        END_IF;
    1: (* STARTING *)
        IF NOT Mode_Auto THEN
            State := 5;
        ELSIF NOT Stop_PB THEN
            State := 0;
        ELSIF tStart.Q THEN
            State := 2;
        END_IF;
    2: (* RUNNING *)
        IF NOT Mode_Auto THEN
            ToManual := TRUE;
            State := 3;
        ELSIF NOT Stop_PB THEN
            ToManual := FALSE;
            State := 3;
        END_IF;
    3: (* STOPPING *)
        IF NOT Mode_Auto THEN
            ToManual := TRUE;
        END_IF;
        IF NOT Pusher1_Extend AND NOT Pusher2_Extend
           AND P1State <> 3 AND P2State <> 3
           AND Pusher1_Retracted AND Pusher2_Retracted THEN
            IF ToManual OR NOT Mode_Auto THEN
                State := 5;
            ELSE
                State := 0;
            END_IF;
            ToManual := FALSE;
        END_IF;
    5: (* MANUAL *)
        IF Mode_Auto THEN
            State := 0;
        END_IF;
END_CASE;

tStart(IN := (State = 1), PT := T#3S);

Run := (State = 2);
Stopping := (State = 3);

(* ---------------- lane 1 full ---------------- *)
tLane1Full(IN := PE_Lane1_Entry AND Lane1_Run, PT := T#2S);
IF tLane1Full.Q THEN
    Lane1Full := TRUE;
END_IF;
IF NOT PE_Lane1_Entry THEN
    Lane1Full := FALSE;
END_IF;

(* ---------------- scanner (any state) ---------------- *)
IF Scan_Done AND Occ[4] AND NOT Rel4 AND NOT Z4Known THEN
    Z4Known := TRUE;
    CASE Scan_Code OF
        1: Z4Dest := 1;
        2, 3: Z4Dest := 2;
    ELSE
        Z4Dest := 3;
    END_CASE;
END_IF;
tScan(IN := Occ[4] AND NOT Rel4 AND PE_Zone4 AND NOT Z4Known, PT := T#500MS);
IF tScan.Q AND NOT Z4Known THEN
    Z4Known := TRUE;
    Z4Dest := 3;
END_IF;

(* ---------------- reroute hold at zone 4 (12 s) ---------------- *)
HeldFull := Run AND Occ[4] AND NOT Rel4 AND Z4Known
            AND (((Z4Dest = 1) AND Lane1Full) OR ((Z4Dest = 2) AND Lane2IsFull));
tReroute(IN := HeldFull, PT := T#12S);
IF tReroute.Q AND HeldFull THEN
    Z4Dest := 3;
    Count_Rerouted := Count_Rerouted + 1;
END_IF;

(* ---------------- sorter eyes ---------------- *)
IF RejEdge THEN
    idx := 0;
    FOR i := 1 TO QN DO
        IF idx = 0 AND QStage[i] = 4 THEN idx := i; END_IF;
    END_FOR;
    IF idx > 0 THEN
        FOR i := idx TO QN - 1 DO
            QDest[i] := QDest[i + 1];
            QStage[i] := QStage[i + 1];
        END_FOR;
        QN := QN - 1;
    END_IF;
END_IF;

IF P2EyeEdge THEN
    idx := 0;
    FOR i := 1 TO QN DO
        IF idx = 0 AND QStage[i] = 2 THEN idx := i; END_IF;
    END_FOR;
    IF idx > 0 THEN
        IF QDest[idx] = 2 THEN
            IF Lane2IsFull THEN
                QDest[idx] := 3;
                QStage[idx] := 4;
                Count_Rerouted := Count_Rerouted + 1;
            ELSE
                QStage[idx] := 3;
                P2State := 1;
            END_IF;
        ELSE
            QStage[idx] := 4;
        END_IF;
    END_IF;
END_IF;

IF P1EyeEdge THEN
    idx := 0;
    FOR i := 1 TO QN DO
        IF idx = 0 AND QStage[i] = 0 THEN idx := i; END_IF;
    END_FOR;
    IF idx > 0 THEN
        IF QDest[idx] = 1 THEN
            IF Lane1Full THEN
                QDest[idx] := 3;
                QStage[idx] := 2;
                Count_Rerouted := Count_Rerouted + 1;
            ELSE
                QStage[idx] := 1;
                P1State := 1;
            END_IF;
        ELSE
            QStage[idx] := 2;
        END_IF;
    END_IF;
END_IF;

(* ---------------- pusher 1 station ---------------- *)
idx := 0;
FOR i := 1 TO QN DO
    IF idx = 0 AND QStage[i] = 1 THEN idx := i; END_IF;
END_FOR;
CASE P1State OF
    1:
        IF idx = 0 THEN
            P1State := 0;
        ELSIF Lane1Full THEN
            QDest[idx] := 3;
            QStage[idx] := 2;
            Count_Rerouted := Count_Rerouted + 1;
            P1State := 0;
        ELSIF Run AND NOT PE_Lane1_Entry AND NOT Robot_In_Zone AND Pusher1_Retracted THEN
            P1State := 2;
        END_IF;
    2:
        IF Pusher1_Extended THEN
            IF idx > 0 THEN
                FOR i := idx TO QN - 1 DO
                    QDest[i] := QDest[i + 1];
                    QStage[i] := QStage[i + 1];
                END_FOR;
                QN := QN - 1;
            END_IF;
            P1State := 3;
        END_IF;
    3:
        IF Pusher1_Retracted THEN
            P1State := 0;
        END_IF;
END_CASE;

(* ---------------- pusher 2 station ---------------- *)
idx := 0;
FOR i := 1 TO QN DO
    IF idx = 0 AND QStage[i] = 3 THEN idx := i; END_IF;
END_FOR;
CASE P2State OF
    1:
        IF idx = 0 THEN
            P2State := 0;
        ELSIF Lane2IsFull THEN
            QDest[idx] := 3;
            QStage[idx] := 4;
            Count_Rerouted := Count_Rerouted + 1;
            P2State := 0;
        ELSIF Run AND Pusher2_Retracted THEN
            P2State := 2;
        END_IF;
    2:
        IF Pusher2_Extended THEN
            Count_Lane2 := Count_Lane2 + 1;
            IF idx > 0 THEN
                FOR i := idx TO QN - 1 DO
                    QDest[i] := QDest[i + 1];
                    QStage[i] := QStage[i + 1];
                END_FOR;
                QN := QN - 1;
            END_IF;
            P2State := 3;
        END_IF;
    3:
        IF Pusher2_Retracted THEN
            P2State := 0;
        END_IF;
END_CASE;

(* pusher valves: interrupted push resumes only in RUNNING; STOPPING completes a stroke in progress *)
P1Cmd := (P1State = 2) AND ((Run AND (Pusher1_Extend OR NOT Robot_In_Zone)) OR (Stopping AND Pusher1_Extend));
P2Cmd := (P2State = 2) AND (Run OR (Stopping AND Pusher2_Extend));

SorterOK := Run AND (P1State = 0) AND (P2State = 0)
            AND Pusher1_Retracted AND Pusher2_Retracted
            AND NOT P1Cmd AND NOT P2Cmd;

(* ---------------- accumulation tracking ---------------- *)
PEZ[1] := PE_Zone1;
PEZ[2] := PE_Zone2;
PEZ[3] := PE_Zone3;
PEZ[4] := PE_Zone4;

FOR n := 1 TO 3 DO
    IF Tr[n] AND NOT PEZ[n] THEN
        Tr[n] := FALSE;
        Occ[n] := FALSE;
    END_IF;
END_FOR;

IF MergeA AND NOT PE_InfeedA THEN MergeA := FALSE; END_IF;
IF MergeB AND NOT PE_InfeedB THEN MergeB := FALSE; END_IF;

IF Rel4 THEN
    IF PE_Sorter_Entry THEN
        SESeen := TRUE;
    ELSIF SESeen THEN
        Rel4 := FALSE;
        SESeen := FALSE;
        Occ[4] := FALSE;
        Z4Known := FALSE;
        Z4Dest := 0;
    END_IF;
END_IF;

IF Run THEN
    (* release from zone 4 onto the sorter *)
    IF Occ[4] AND NOT Rel4 AND PE_Zone4 AND Z4Known AND SorterOK AND QN < 8 THEN
        CASE Z4Dest OF
            1: DestOK := NOT Lane1Full;
            2: DestOK := NOT Lane2IsFull;
        ELSE
            DestOK := NOT Reject_Full;
        END_CASE;
        IF DestOK THEN
            Rel4 := TRUE;
            SESeen := FALSE;
            QN := QN + 1;
            QDest[QN] := Z4Dest;
            QStage[QN] := 0;
        END_IF;
    END_IF;

    (* zone to zone transfers, downstream first *)
    FOR n := 3 TO 1 BY -1 DO
        IF Occ[n] AND NOT Tr[n] AND PEZ[n] AND NOT Occ[n + 1] THEN
            Tr[n] := TRUE;
            Occ[n + 1] := TRUE;
        END_IF;
    END_FOR;

    (* merge *)
    IF NOT Occ[1] AND NOT MergeA AND NOT MergeB THEN
        IF PE_InfeedA AND PE_InfeedB THEN
            IF LastWasA THEN
                MergeB := TRUE;
                LastWasA := FALSE;
            ELSE
                MergeA := TRUE;
                LastWasA := TRUE;
            END_IF;
            Occ[1] := TRUE;
        ELSIF PE_InfeedA THEN
            MergeA := TRUE;
            LastWasA := TRUE;
            Occ[1] := TRUE;
        ELSIF PE_InfeedB THEN
            MergeB := TRUE;
            LastWasA := FALSE;
            Occ[1] := TRUE;
        END_IF;
    END_IF;
END_IF;

(* ---------------- outputs ---------------- *)
JogOK := (State = 5) AND Jog_PB;

InfeedA_Run := (Run AND (MergeA OR NOT PE_InfeedA)) OR (JogOK AND Jog_Select = 1);
InfeedB_Run := (Run AND (MergeB OR NOT PE_InfeedB)) OR (JogOK AND Jog_Select = 2);
Zone1_Run := Run AND (MergeA OR MergeB OR Tr[1] OR (Occ[1] AND NOT PE_Zone1));
Zone2_Run := Run AND (Tr[1] OR Tr[2] OR (Occ[2] AND NOT PE_Zone2));
Zone3_Run := Run AND (Tr[2] OR Tr[3] OR (Occ[3] AND NOT PE_Zone3));
IF Rel4 THEN
    Zone4_Run := SorterOK;
ELSE
    Zone4_Run := Run AND (Tr[3] OR (Occ[4] AND NOT PE_Zone4));
END_IF;
Sorter_Run := SorterOK;
Pusher1_Extend := P1Cmd;
Pusher2_Extend := P2Cmd;
Lane1_Run := ((Run OR (JogOK AND Jog_Select = 3)) AND NOT Robot_In_Zone);
Box_Ready := Run AND Robot_Ready AND BoxAtPick AND NOT Robot_Pick_Done;
Horn := (State = 1);

Lamp_Green := (State = 1) OR (State = 2) OR (State = 3);
Lamp_Amber := (State = 0) OR (State = 5);
Lamp_Red := (State = 4);
Lamp_Blue := Lane1Full OR Lane2IsFull OR Reject_Full;

Machine_State := State;
IF State <> 4 THEN
    Fault_Code := 0;
END_IF;

END_FUNCTION_BLOCK
```