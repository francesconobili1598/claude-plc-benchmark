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
    (* Notes on requirements as they stand:
       - I/O list rev C: PE_Pick TRUE = no box (NC), Lane2_Full TRUE = chute NOT full (NC).
       - Minutes 2026-11-18 (approved): Scan_Code 3 -> lane 2; zone eye jam time 6 s.
       - PM email 2026-11-25: reroute hold 12 s; robot timeout 10 s.
       - Maintenance request (horn 5 s) is not confirmed by the PM: horn stays 3 s. *)
    State : INT := 0;
    FaultLatched : BOOL := FALSE;
    FaultCodeMem : INT := 0;
    NewFault : INT := 0;

    StartPrev : BOOL := TRUE;   (* held Start at power-up must not start *)
    ResetPrev : BOOL := FALSE;
    Zone4Prev : BOOL := FALSE;
    P1EyePrev : BOOL := FALSE;
    P2EyePrev : BOOL := FALSE;
    RejEyePrev : BOOL := FALSE;
    PickDonePrev : BOOL := FALSE;

    StartEdge : BOOL;
    ResetEdge : BOOL;
    Zone4Rise : BOOL;
    P1Rise : BOOL;
    P1Fall : BOOL;
    P2Rise : BOOL;
    P2Fall : BOOL;
    RejRise : BOOL;
    RejFall : BOOL;

    RunAuto : BOOL;
    JogActive : BOOL;
    Lane1FullLatch : BOOL := FALSE;
    Lane2FullPhys : BOOL;
    BoxAtPick : BOOL;
    JamAny : BOOL;
    ResetOK : BOOL;

    TmrHorn : TON;
    TmrScan : TON;
    TmrReroute : TON;
    TmrLane1Full : TON;
    TmrP1Ext : TON;
    TmrP1Ret : TON;
    TmrP2Ext : TON;
    TmrP2Ret : TON;
    TmrPSensor : TON;
    TmrJamInA : TON;
    TmrJamInB : TON;
    TmrJamZ1 : TON;
    TmrJamZ2 : TON;
    TmrJamZ3 : TON;
    TmrJamZ4 : TON;
    TmrJamP1 : TON;
    TmrJamP2 : TON;
    TmrJamRej : TON;
    TmrRobot : TON;

    MergingA : BOOL := FALSE;
    MergingB : BOOL := FALSE;
    LastMerged : INT := 0;      (* 0 none, 1 = A, 2 = B *)
    Occ1 : BOOL := FALSE;
    Occ2 : BOOL := FALSE;
    Occ3 : BOOL := FALSE;
    Occ4 : BOOL := FALSE;
    Xfer1 : BOOL := FALSE;
    Xfer2 : BOOL := FALSE;
    Xfer3 : BOOL := FALSE;
    Z4Release : BOOL := FALSE;
    Z4EntrySeen : BOOL := FALSE;
    Z4Dest : INT := -1;         (* -1 unknown, 0 reject, 1 lane 1, 2 lane 2 *)
    ScanWait : BOOL := FALSE;

    (* boxes on the sorter, index 0 = oldest *)
    QDest : ARRAY[0..7] OF INT;
    QStage : ARRAY[0..7] OF INT; (* 0 before P1 eye, 1 at P1 eye, 2 between, 3 at P2 eye, 4 to end, 5 at reject eye *)
    QCount : INT := 0;
    i : INT;
    k : INT;
    idx : INT;

    P1State : INT := 0;         (* 0 idle, 1 box waiting, 2 extending, 3 retracting *)
    P2State : INT := 0;
    SorterOK : BOOL;
    DestFree : BOOL;
END_VAR

(* ================= derived inputs and edges ================= *)
Lane2FullPhys := NOT Lane2_Full;   (* rev C: NC wired, TRUE = not full *)
BoxAtPick := NOT PE_Pick;          (* rev C: TRUE = beam clear, no box *)

StartEdge := Start_PB AND NOT StartPrev;
StartPrev := Start_PB;
ResetEdge := Reset_PB AND NOT ResetPrev;
ResetPrev := Reset_PB;
Zone4Rise := PE_Zone4 AND NOT Zone4Prev;
Zone4Prev := PE_Zone4;
P1Rise := PE_Pusher1 AND NOT P1EyePrev;
P1Fall := NOT PE_Pusher1 AND P1EyePrev;
P1EyePrev := PE_Pusher1;
P2Rise := PE_Pusher2 AND NOT P2EyePrev;
P2Fall := NOT PE_Pusher2 AND P2EyePrev;
P2EyePrev := PE_Pusher2;
RejRise := PE_Reject AND NOT RejEyePrev;
RejFall := NOT PE_Reject AND RejEyePrev;
RejEyePrev := PE_Reject;

(* ================= counters valid in any state ================= *)
IF Robot_Pick_Done AND NOT PickDonePrev THEN
    Count_Lane1 := Count_Lane1 + 1;
END_IF;
PickDonePrev := Robot_Pick_Done;

IF RejRise THEN
    Count_Reject := Count_Reject + 1;
END_IF;

(* ================= lane 1 full ================= *)
TmrLane1Full(IN := PE_Lane1_Entry AND Lane1_Run, PT := T#2s);
IF TmrLane1Full.Q THEN
    Lane1FullLatch := TRUE;
END_IF;
IF NOT PE_Lane1_Entry THEN
    Lane1FullLatch := FALSE;
END_IF;

(* ================= fault timers (outputs of previous scan) ================= *)
TmrP1Ext(IN := Pusher1_Extend AND NOT Pusher1_Extended, PT := T#1s);
TmrP1Ret(IN := NOT Pusher1_Extend AND NOT Pusher1_Retracted, PT := T#1s);
TmrP2Ext(IN := Pusher2_Extend AND NOT Pusher2_Extended, PT := T#1s);
TmrP2Ret(IN := NOT Pusher2_Extend AND NOT Pusher2_Retracted, PT := T#1s);
TmrPSensor(IN := (Pusher1_Retracted AND Pusher1_Extended) OR (Pusher2_Retracted AND Pusher2_Extended), PT := T#100ms);
TmrJamInA(IN := PE_InfeedA AND InfeedA_Run, PT := T#4s);
TmrJamInB(IN := PE_InfeedB AND InfeedB_Run, PT := T#4s);
TmrJamZ1(IN := PE_Zone1 AND Zone1_Run, PT := T#6s);
TmrJamZ2(IN := PE_Zone2 AND Zone2_Run, PT := T#6s);
TmrJamZ3(IN := PE_Zone3 AND Zone3_Run, PT := T#6s);
TmrJamZ4(IN := PE_Zone4 AND Zone4_Run, PT := T#6s);
TmrJamP1(IN := PE_Pusher1 AND Sorter_Run, PT := T#4s);
TmrJamP2(IN := PE_Pusher2 AND Sorter_Run, PT := T#4s);
TmrJamRej(IN := PE_Reject AND Sorter_Run, PT := T#4s);
TmrRobot(IN := Robot_In_Zone, PT := T#10s);

JamAny := TmrJamInA.Q OR TmrJamInB.Q OR TmrJamZ1.Q OR TmrJamZ2.Q OR TmrJamZ3.Q OR TmrJamZ4.Q
          OR TmrJamP1.Q OR TmrJamP2.Q OR TmrJamRej.Q;

(* ================= reset ================= *)
ResetOK := EStop_OK AND Guard_Sorter_Closed AND Guard_Robot_Closed
           AND NOT (Pusher1_Retracted AND Pusher1_Extended)
           AND NOT (Pusher2_Retracted AND Pusher2_Extended)
           AND NOT Robot_Fault AND NOT Robot_In_Zone;
IF FaultLatched AND ResetEdge AND ResetOK THEN
    FaultLatched := FALSE;
    FaultCodeMem := 0;
    IF Mode_Auto THEN
        State := 0;
    ELSE
        State := 5;
    END_IF;
END_IF;

(* ================= fault detection ================= *)
NewFault := 0;
IF NOT EStop_OK THEN
    NewFault := 1;
ELSIF NOT Guard_Sorter_Closed THEN
    NewFault := 2;
ELSIF NOT Guard_Robot_Closed THEN
    NewFault := 3;
ELSIF TmrP1Ext.Q OR TmrP1Ret.Q THEN
    NewFault := 4;
ELSIF TmrP2Ext.Q OR TmrP2Ret.Q THEN
    NewFault := 5;
ELSIF TmrPSensor.Q THEN
    NewFault := 6;
ELSIF JamAny THEN
    NewFault := 7;
ELSIF Robot_Fault THEN
    NewFault := 8;
ELSIF TmrRobot.Q THEN
    NewFault := 9;
END_IF;

IF NewFault <> 0 THEN
    IF NOT FaultLatched THEN
        FaultLatched := TRUE;
        FaultCodeMem := NewFault;
    ELSIF NewFault = 1 THEN
        FaultCodeMem := 1;
    END_IF;
END_IF;

(* ================= machine state ================= *)
IF FaultLatched THEN
    State := 4;
ELSE
    CASE State OF
        0:
            IF NOT Mode_Auto THEN
                State := 5;
            ELSIF StartEdge AND Stop_PB AND EStop_OK AND Guard_Sorter_Closed AND Guard_Robot_Closed THEN
                State := 1;
            END_IF;
        1:
            IF NOT Mode_Auto THEN
                State := 5;
            ELSIF NOT Stop_PB THEN
                State := 0;
            END_IF;
        2:
            IF (NOT Stop_PB) OR (NOT Mode_Auto) THEN
                State := 3;
            END_IF;
        3:
            IF P1State <> 2 AND P1State <> 3 AND P2State <> 2 AND P2State <> 3
               AND Pusher1_Retracted AND Pusher2_Retracted THEN
                IF Mode_Auto THEN
                    State := 0;
                ELSE
                    State := 5;
                END_IF;
            END_IF;
        5:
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

TmrHorn(IN := (State = 1), PT := T#3s);
IF State = 1 AND TmrHorn.Q THEN
    State := 2;
END_IF;

RunAuto := (State = 2) AND NOT FaultLatched;

(* ================= scanner (any state) ================= *)
IF Zone4Rise AND NOT Z4Release THEN
    Z4Dest := -1;
    ScanWait := TRUE;
END_IF;
IF ScanWait AND Scan_Done THEN
    CASE Scan_Code OF
        1: Z4Dest := 1;
        2, 3: Z4Dest := 2;
    ELSE
        Z4Dest := 0;
    END_CASE;
    ScanWait := FALSE;
END_IF;
TmrScan(IN := ScanWait, PT := T#500ms);
IF TmrScan.Q THEN
    Z4Dest := 0;
    ScanWait := FALSE;
END_IF;

(* ================= occupancy self-heal from eyes ================= *)
IF PE_Zone1 THEN Occ1 := TRUE; END_IF;
IF PE_Zone2 THEN Occ2 := TRUE; END_IF;
IF PE_Zone3 THEN Occ3 := TRUE; END_IF;
IF PE_Zone4 THEN Occ4 := TRUE; END_IF;

(* ================= sorter eye events ================= *)
IF P1Rise THEN
    idx := -1;
    FOR i := 0 TO QCount - 1 DO
        IF idx < 0 AND QStage[i] = 0 THEN idx := i; END_IF;
    END_FOR;
    IF idx >= 0 THEN
        QStage[idx] := 1;
        IF QDest[idx] = 1 THEN
            IF Lane1FullLatch THEN
                QDest[idx] := 0;
                Count_Rerouted := Count_Rerouted + 1;
            ELSE
                P1State := 1;
            END_IF;
        END_IF;
    END_IF;
END_IF;
IF P1Fall AND P1State <> 1 THEN
    idx := -1;
    FOR i := 0 TO QCount - 1 DO
        IF idx < 0 AND QStage[i] = 1 THEN idx := i; END_IF;
    END_FOR;
    IF idx >= 0 THEN QStage[idx] := 2; END_IF;
END_IF;

IF P2Rise THEN
    idx := -1;
    FOR i := 0 TO QCount - 1 DO
        IF idx < 0 AND QStage[i] = 2 THEN idx := i; END_IF;
    END_FOR;
    IF idx >= 0 THEN
        QStage[idx] := 3;
        IF QDest[idx] = 2 THEN
            IF Lane2FullPhys THEN
                QDest[idx] := 0;
                Count_Rerouted := Count_Rerouted + 1;
            ELSE
                P2State := 1;
            END_IF;
        END_IF;
    END_IF;
END_IF;
IF P2Fall AND P2State <> 1 THEN
    idx := -1;
    FOR i := 0 TO QCount - 1 DO
        IF idx < 0 AND QStage[i] = 3 THEN idx := i; END_IF;
    END_FOR;
    IF idx >= 0 THEN QStage[idx] := 4; END_IF;
END_IF;

IF RejRise THEN
    idx := -1;
    FOR i := 0 TO QCount - 1 DO
        IF idx < 0 AND QStage[i] = 4 THEN idx := i; END_IF;
    END_FOR;
    IF idx >= 0 THEN QStage[idx] := 5; END_IF;
END_IF;
IF RejFall THEN
    idx := -1;
    FOR i := 0 TO QCount - 1 DO
        IF idx < 0 AND QStage[i] = 5 THEN idx := i; END_IF;
    END_FOR;
    IF idx >= 0 THEN
        FOR k := idx TO QCount - 2 DO
            QDest[k] := QDest[k + 1];
            QStage[k] := QStage[k + 1];
        END_FOR;
        QCount := QCount - 1;
    END_IF;
END_IF;

(* ================= pusher 1 ================= *)
CASE P1State OF
    1:
        idx := -1;
        FOR i := 0 TO QCount - 1 DO
            IF idx < 0 AND QStage[i] = 1 THEN idx := i; END_IF;
        END_FOR;
        IF idx < 0 THEN
            P1State := 0;
        ELSIF QDest[idx] <> 1 THEN
            P1State := 0;
        ELSIF Lane1FullLatch THEN
            QDest[idx] := 0;
            Count_Rerouted := Count_Rerouted + 1;
            P1State := 0;
        ELSIF RunAuto AND NOT PE_Lane1_Entry AND NOT Robot_In_Zone AND Pusher1_Retracted THEN
            FOR k := idx TO QCount - 2 DO
                QDest[k] := QDest[k + 1];
                QStage[k] := QStage[k + 1];
            END_FOR;
            QCount := QCount - 1;
            P1State := 2;
        END_IF;
    2:
        IF Pusher1_Extended THEN
            P1State := 3;
        END_IF;
    3:
        IF Pusher1_Retracted AND NOT Pusher1_Extended THEN
            P1State := 0;
        END_IF;
END_CASE;

(* ================= pusher 2 ================= *)
CASE P2State OF
    1:
        idx := -1;
        FOR i := 0 TO QCount - 1 DO
            IF idx < 0 AND QStage[i] = 3 THEN idx := i; END_IF;
        END_FOR;
        IF idx < 0 THEN
            P2State := 0;
        ELSIF QDest[idx] <> 2 THEN
            P2State := 0;
        ELSIF Lane2FullPhys THEN
            QDest[idx] := 0;
            Count_Rerouted := Count_Rerouted + 1;
            P2State := 0;
        ELSIF RunAuto AND Pusher2_Retracted THEN
            FOR k := idx TO QCount - 2 DO
                QDest[k] := QDest[k + 1];
                QStage[k] := QStage[k + 1];
            END_FOR;
            QCount := QCount - 1;
            P2State := 2;
        END_IF;
    2:
        IF Pusher2_Extended THEN
            Count_Lane2 := Count_Lane2 + 1;
            P2State := 3;
        END_IF;
    3:
        IF Pusher2_Retracted AND NOT Pusher2_Extended THEN
            P2State := 0;
        END_IF;
END_CASE;

(* ================= completions of moves ================= *)
IF Z4Release THEN
    IF PE_Sorter_Entry THEN
        Z4EntrySeen := TRUE;
    ELSIF Z4EntrySeen THEN
        Z4Release := FALSE;
        Z4EntrySeen := FALSE;
        Occ4 := FALSE;
        Z4Dest := -1;
    END_IF;
END_IF;
IF Xfer3 AND NOT PE_Zone3 THEN
    Xfer3 := FALSE;
    Occ3 := FALSE;
END_IF;
IF Xfer2 AND NOT PE_Zone2 THEN
    Xfer2 := FALSE;
    Occ2 := FALSE;
END_IF;
IF Xfer1 AND NOT PE_Zone1 THEN
    Xfer1 := FALSE;
    Occ1 := FALSE;
END_IF;
IF MergingA AND NOT PE_InfeedA THEN
    MergingA := FALSE;
END_IF;
IF MergingB AND NOT PE_InfeedB THEN
    MergingB := FALSE;
END_IF;

(* ================= sorter permission ================= *)
SorterOK := RunAuto AND (P1State = 0) AND (P2State = 0) AND Pusher1_Retracted AND Pusher2_Retracted;

(* ================= reroute hold at zone 4 (12 s) ================= *)
TmrReroute(IN := RunAuto AND Occ4 AND NOT Z4Release AND PE_Zone4 AND
                 (((Z4Dest = 1) AND Lane1FullLatch) OR ((Z4Dest = 2) AND Lane2FullPhys)),
           PT := T#12s);
IF TmrReroute.Q THEN
    Z4Dest := 0;
    Count_Rerouted := Count_Rerouted + 1;
END_IF;

(* ================= release onto sorter ================= *)
IF SorterOK AND Occ4 AND NOT Z4Release AND PE_Zone4 AND (Z4Dest >= 0) AND (QCount < 8) THEN
    CASE Z4Dest OF
        1: DestFree := NOT Lane1FullLatch;
        2: DestFree := NOT Lane2FullPhys;
    ELSE
        DestFree := NOT Reject_Full;
    END_CASE;
    IF DestFree THEN
        Z4Release := TRUE;
        Z4EntrySeen := FALSE;
        QDest[QCount] := Z4Dest;
        QStage[QCount] := 0;
        QCount := QCount + 1;
    END_IF;
END_IF;

(* ================= zone transfers (downstream first) ================= *)
IF RunAuto AND Occ3 AND PE_Zone3 AND NOT Xfer3 AND NOT Occ4 THEN
    Xfer3 := TRUE;
    Occ4 := TRUE;
    Z4Dest := -1;
END_IF;
IF RunAuto AND Occ2 AND PE_Zone2 AND NOT Xfer2 AND NOT Occ3 THEN
    Xfer2 := TRUE;
    Occ3 := TRUE;
END_IF;
IF RunAuto AND Occ1 AND PE_Zone1 AND NOT Xfer1 AND NOT Occ2 THEN
    Xfer1 := TRUE;
    Occ2 := TRUE;
END_IF;

(* ================= merge ================= *)
IF RunAuto AND NOT Occ1 AND NOT MergingA AND NOT MergingB THEN
    IF PE_InfeedA AND PE_InfeedB THEN
        IF LastMerged = 1 THEN
            MergingB := TRUE;
            LastMerged := 2;
        ELSE
            MergingA := TRUE;
            LastMerged := 1;
        END_IF;
        Occ1 := TRUE;
    ELSIF PE_InfeedA THEN
        MergingA := TRUE;
        LastMerged := 1;
        Occ1 := TRUE;
    ELSIF PE_InfeedB THEN
        MergingB := TRUE;
        LastMerged := 2;
        Occ1 := TRUE;
    END_IF;
END_IF;

(* ================= outputs ================= *)
JogActive := (State = 5) AND NOT FaultLatched AND Jog_PB;

InfeedA_Run := (RunAuto AND ((NOT PE_InfeedA) OR MergingA)) OR (JogActive AND (Jog_Select = 1));
InfeedB_Run := (RunAuto AND ((NOT PE_InfeedB) OR MergingB)) OR (JogActive AND (Jog_Select = 2));

Zone1_Run := RunAuto AND (MergingA OR MergingB OR Xfer1 OR (Occ1 AND NOT PE_Zone1));
Zone2_Run := RunAuto AND (Xfer1 OR Xfer2 OR (Occ2 AND NOT PE_Zone2));
Zone3_Run := RunAuto AND (Xfer2 OR Xfer3 OR (Occ3 AND NOT PE_Zone3));

Sorter_Run := SorterOK;
Zone4_Run := RunAuto AND (Xfer3 OR (Occ4 AND NOT PE_Zone4 AND NOT Z4Release) OR (Z4Release AND SorterOK));

Lane1_Run := (RunAuto AND NOT Robot_In_Zone) OR (JogActive AND (Jog_Select = 3) AND NOT Robot_In_Zone);

Pusher1_Extend := (P1State = 2) AND ((State = 2) OR (State = 3)) AND NOT FaultLatched;
Pusher2_Extend := (P2State = 2) AND ((State = 2) OR (State = 3)) AND NOT FaultLatched;

Box_Ready := RunAuto AND Robot_Ready AND BoxAtPick AND NOT Robot_Pick_Done;

Horn := (State = 1) AND NOT FaultLatched;

Lamp_Green := (State = 1) OR (State = 2) OR (State = 3);
Lamp_Amber := (State = 0) OR (State = 5);
Lamp_Red := (State = 4);
Lamp_Blue := Lane1FullLatch OR Lane2FullPhys OR Reject_Full;

Machine_State := State;
Fault_Code := FaultCodeMem;

END_FUNCTION_BLOCK
```