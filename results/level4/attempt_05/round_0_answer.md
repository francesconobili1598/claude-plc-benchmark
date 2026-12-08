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
    (* Notes on the requirement baseline:
       - I/O list rev C: PE_Pick TRUE = no box at pick; Lane2_Full TRUE = chute NOT full.
       - Minutes 2026-11-18 (approved): Scan_Code 3 -> lane 2; zone eye jam time 6 s.
       - PM email 2026-11-25: reroute hold 12 s; robot timeout 10 s.
       - Maintenance request (horn 5 s) is not confirmed by the PM: horn stays 3 s. *)
    FirstScan : BOOL := TRUE;
    StartPrev : BOOL := TRUE;
    ResetPrev : BOOL := TRUE;
    PickDonePrev : BOOL;
    RejectEyePrev : BOOL;
    P1EyePrev : BOOL;
    P2EyePrev : BOOL;
    StartEdge : BOOL;
    ResetEdge : BOOL;

    State : INT := 0;
    Faulted : BOOL;
    NewFault : INT;
    Running : BOOL;
    Stopping : BOOL;

    HornTmr : TON;
    TmrP1Ext : TON;
    TmrP1Ret : TON;
    TmrP2Ext : TON;
    TmrP2Ret : TON;
    TmrP1Both : TON;
    TmrP2Both : TON;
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
    TmrLane1Full : TON;
    TmrScan : TON;
    TmrReroute : TON;

    Lane1Full : BOOL;
    Lane2IsFull : BOOL;
    BoxAtPick : BOOL;
    Lane1RunCmd : BOOL;

    Occ : ARRAY[1..4] OF BOOL;
    Mov : ARRAY[1..4] OF BOOL;
    PEz : ARRAY[1..4] OF BOOL;

    Z4DestKnown : BOOL;
    Z4Dest : INT;
    Z4SeenEntry : BOOL;
    CanTake : BOOL;

    MergeSrc : INT;
    LastMerge : INT := 2;
    Sel : INT;

    QA : ARRAY[0..7] OF INT;
    QACnt : INT;
    QB : ARRAY[0..7] OF INT;
    QBCnt : INT;

    P1Phase : INT;   (* 0 idle, 1 lane-1 box waiting, 2 extending, 3 retracting, 4 box passing *)
    P1Dest : INT;
    P2Phase : INT;
    P2Dest : INT;

    Pause : BOOL;
    SorterReady : BOOL;
    SorterRunCmd : BOOL;
    i : INT;
END_VAR

(* ---------------- input preparation ---------------- *)
PEz[1] := PE_Zone1;
PEz[2] := PE_Zone2;
PEz[3] := PE_Zone3;
PEz[4] := PE_Zone4;
Lane2IsFull := NOT Lane2_Full;   (* NC wired, rev C *)
BoxAtPick := NOT PE_Pick;        (* dark-on, NC wired, rev C *)

IF FirstScan THEN
    FirstScan := FALSE;
    IF Mode_Auto THEN
        State := 0;
    ELSE
        State := 5;
    END_IF;
    FOR i := 1 TO 4 DO
        Occ[i] := PEz[i];
        Mov[i] := FALSE;
    END_FOR;
    StartPrev := TRUE;
    ResetPrev := Reset_PB;
    PickDonePrev := Robot_Pick_Done;
    RejectEyePrev := PE_Reject;
    P1EyePrev := PE_Pusher1;
    P2EyePrev := PE_Pusher2;
    Count_Lane1 := 0;
    Count_Lane2 := 0;
    Count_Reject := 0;
    Count_Rerouted := 0;
    Fault_Code := 0;
    Faulted := FALSE;
END_IF;

StartEdge := Start_PB AND NOT StartPrev;
StartPrev := Start_PB;
ResetEdge := Reset_PB AND NOT ResetPrev;
ResetPrev := Reset_PB;

(* ---------------- counters on events (any state) ---------------- *)
IF Robot_Pick_Done AND NOT PickDonePrev THEN
    Count_Lane1 := Count_Lane1 + 1;
END_IF;
PickDonePrev := Robot_Pick_Done;

IF PE_Reject AND NOT RejectEyePrev THEN
    Count_Reject := Count_Reject + 1;
END_IF;
RejectEyePrev := PE_Reject;

(* ---------------- fault detection ---------------- *)
TmrP1Ext(IN := Pusher1_Extend AND NOT Pusher1_Extended, PT := T#1s);
TmrP1Ret(IN := (P1Phase = 3) AND NOT Pusher1_Extend AND NOT Pusher1_Retracted, PT := T#1s);
TmrP2Ext(IN := Pusher2_Extend AND NOT Pusher2_Extended, PT := T#1s);
TmrP2Ret(IN := (P2Phase = 3) AND NOT Pusher2_Extend AND NOT Pusher2_Retracted, PT := T#1s);
TmrP1Both(IN := Pusher1_Retracted AND Pusher1_Extended, PT := T#100ms);
TmrP2Both(IN := Pusher2_Retracted AND Pusher2_Extended, PT := T#100ms);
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
ELSIF TmrP1Both.Q OR TmrP2Both.Q THEN
    NewFault := 6;
ELSIF TmrJamInA.Q OR TmrJamInB.Q OR TmrJamZ1.Q OR TmrJamZ2.Q OR TmrJamZ3.Q OR TmrJamZ4.Q
      OR TmrJamP1.Q OR TmrJamP2.Q OR TmrJamRej.Q THEN
    NewFault := 7;
ELSIF Robot_Fault THEN
    NewFault := 8;
ELSIF TmrRobot.Q THEN
    NewFault := 9;
END_IF;

(* reset *)
IF Faulted AND ResetEdge AND EStop_OK AND Guard_Sorter_Closed AND Guard_Robot_Closed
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

(* latch *)
IF NewFault <> 0 THEN
    IF NOT Faulted THEN
        Faulted := TRUE;
        Fault_Code := NewFault;
    ELSIF NewFault = 1 THEN
        Fault_Code := 1;
    END_IF;
END_IF;
IF Faulted THEN
    State := 4;
END_IF;

(* ---------------- state machine ---------------- *)
HornTmr(IN := (State = 1), PT := T#3s);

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
            ELSIF HornTmr.Q THEN
                State := 2;
            END_IF;
        2: (* RUNNING *)
            IF (NOT Stop_PB) OR (NOT Mode_Auto) THEN
                State := 3;
            END_IF;
        3: (* STOPPING *)
            IF (P1Phase <> 2) AND (P1Phase <> 3) AND (P2Phase <> 2) AND (P2Phase <> 3)
               AND Pusher1_Retracted AND Pusher2_Retracted THEN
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
        State := 0;
    END_CASE;
END_IF;

Running := (State = 2) AND NOT Faulted;
Stopping := (State = 3) AND NOT Faulted;

(* ---------------- lane 1 ---------------- *)
Lane1RunCmd := NOT Faulted AND NOT Robot_In_Zone AND
               (Running OR ((State = 5) AND Jog_PB AND (Jog_Select = 3)));
TmrLane1Full(IN := PE_Lane1_Entry AND Lane1RunCmd, PT := T#2s);
Lane1Full := TmrLane1Full.Q;

(* ---------------- pusher 1 station ---------------- *)
IF (P1Phase = 3) AND Pusher1_Retracted AND NOT Pusher1_Extended THEN
    P1Phase := 0;
END_IF;
IF (P1Phase = 2) AND Pusher1_Extended THEN
    P1Phase := 3;
END_IF;
IF (P1Phase = 4) AND NOT PE_Pusher1 THEN
    IF QBCnt < 8 THEN
        QB[QBCnt] := P1Dest;
        QBCnt := QBCnt + 1;
    END_IF;
    P1Phase := 0;
END_IF;
IF PE_Pusher1 AND NOT P1EyePrev AND (P1Phase = 0) THEN
    IF QACnt > 0 THEN
        P1Dest := QA[0];
        FOR i := 0 TO 6 DO
            QA[i] := QA[i + 1];
        END_FOR;
        QACnt := QACnt - 1;
    ELSE
        P1Dest := 3;
    END_IF;
    IF P1Dest = 1 THEN
        P1Phase := 1;
    ELSE
        P1Phase := 4;
    END_IF;
END_IF;
P1EyePrev := PE_Pusher1;
IF P1Phase = 1 THEN
    IF Lane1Full THEN
        P1Dest := 3;
        Count_Rerouted := Count_Rerouted + 1;
        P1Phase := 4;
    ELSIF Running AND NOT PE_Lane1_Entry AND NOT Robot_In_Zone AND Pusher1_Retracted THEN
        P1Phase := 2;
    END_IF;
END_IF;

(* ---------------- pusher 2 station ---------------- *)
IF (P2Phase = 3) AND Pusher2_Retracted AND NOT Pusher2_Extended THEN
    P2Phase := 0;
END_IF;
IF (P2Phase = 2) AND Pusher2_Extended THEN
    P2Phase := 3;
    Count_Lane2 := Count_Lane2 + 1;
END_IF;
IF (P2Phase = 4) AND NOT PE_Pusher2 THEN
    P2Phase := 0;
END_IF;
IF PE_Pusher2 AND NOT P2EyePrev AND (P2Phase = 0) THEN
    IF QBCnt > 0 THEN
        P2Dest := QB[0];
        FOR i := 0 TO 6 DO
            QB[i] := QB[i + 1];
        END_FOR;
        QBCnt := QBCnt - 1;
    ELSE
        P2Dest := 3;
    END_IF;
    IF P2Dest = 2 THEN
        P2Phase := 1;
    ELSE
        P2Phase := 4;
    END_IF;
END_IF;
P2EyePrev := PE_Pusher2;
IF P2Phase = 1 THEN
    IF Lane2IsFull THEN
        P2Dest := 3;
        Count_Rerouted := Count_Rerouted + 1;
        P2Phase := 4;
    ELSIF Running AND Pusher2_Retracted THEN
        P2Phase := 2;
    END_IF;
END_IF;

Pause := ((P1Phase >= 1) AND (P1Phase <= 3)) OR ((P2Phase >= 1) AND (P2Phase <= 3));
SorterReady := NOT Pause AND Pusher1_Retracted AND Pusher2_Retracted
               AND NOT Pusher1_Extended AND NOT Pusher2_Extended;
SorterRunCmd := Running AND SorterReady;

(* ---------------- accumulation tracking ---------------- *)
FOR i := 1 TO 4 DO
    Occ[i] := Occ[i] OR PEz[i];
END_FOR;

(* Zone 4: release completion *)
IF Mov[4] THEN
    IF PE_Sorter_Entry THEN
        Z4SeenEntry := TRUE;
    ELSIF Z4SeenEntry THEN
        Occ[4] := FALSE;
        Mov[4] := FALSE;
        Z4SeenEntry := FALSE;
    END_IF;
END_IF;

(* scanner capture (any state) *)
IF Scan_Done AND NOT Z4DestKnown AND NOT Mov[4] AND Occ[4] THEN
    IF Scan_Code = 1 THEN
        Z4Dest := 1;
    ELSIF (Scan_Code = 2) OR (Scan_Code = 3) THEN
        Z4Dest := 2;
    ELSE
        Z4Dest := 3;
    END_IF;
    Z4DestKnown := TRUE;
END_IF;
TmrScan(IN := PE_Zone4 AND NOT Mov[4] AND NOT Z4DestKnown, PT := T#500ms);
IF TmrScan.Q AND NOT Z4DestKnown THEN
    Z4Dest := 3;
    Z4DestKnown := TRUE;
END_IF;

(* reroute hold at zone 4 *)
TmrReroute(IN := Running AND Occ[4] AND PE_Zone4 AND NOT Mov[4] AND Z4DestKnown
                 AND (((Z4Dest = 1) AND Lane1Full) OR ((Z4Dest = 2) AND Lane2IsFull)),
           PT := T#12s);
IF TmrReroute.Q AND ((Z4Dest = 1) OR (Z4Dest = 2)) THEN
    Z4Dest := 3;
    Count_Rerouted := Count_Rerouted + 1;
END_IF;

(* release onto sorter *)
CanTake := ((Z4Dest = 1) AND NOT Lane1Full)
        OR ((Z4Dest = 2) AND NOT Lane2IsFull)
        OR ((Z4Dest = 3) AND NOT Reject_Full);
IF SorterRunCmd AND Occ[4] AND PE_Zone4 AND NOT Mov[4] AND Z4DestKnown AND CanTake THEN
    Mov[4] := TRUE;
    Z4SeenEntry := FALSE;
    IF QACnt < 8 THEN
        QA[QACnt] := Z4Dest;
        QACnt := QACnt + 1;
    END_IF;
    Z4DestKnown := FALSE;
END_IF;

(* Zones 3..1 *)
FOR i := 3 TO 1 BY -1 DO
    IF Mov[i] AND NOT PEz[i] THEN
        Occ[i] := FALSE;
        Mov[i] := FALSE;
    END_IF;
    IF Running AND Occ[i] AND PEz[i] AND NOT Mov[i] AND NOT Occ[i + 1] THEN
        Mov[i] := TRUE;
        Occ[i + 1] := TRUE;
    END_IF;
END_FOR;

(* merge *)
IF (MergeSrc = 1) AND NOT PE_InfeedA THEN
    MergeSrc := 0;
END_IF;
IF (MergeSrc = 2) AND NOT PE_InfeedB THEN
    MergeSrc := 0;
END_IF;
IF (MergeSrc = 0) AND Running AND NOT Occ[1] THEN
    Sel := 0;
    IF PE_InfeedA AND PE_InfeedB THEN
        IF LastMerge = 1 THEN
            Sel := 2;
        ELSE
            Sel := 1;
        END_IF;
    ELSIF PE_InfeedA THEN
        Sel := 1;
    ELSIF PE_InfeedB THEN
        Sel := 2;
    END_IF;
    IF Sel <> 0 THEN
        MergeSrc := Sel;
        LastMerge := Sel;
        Occ[1] := TRUE;
    END_IF;
END_IF;

(* ---------------- outputs ---------------- *)
IF Faulted THEN
    InfeedA_Run := FALSE;
    InfeedB_Run := FALSE;
    Zone1_Run := FALSE;
    Zone2_Run := FALSE;
    Zone3_Run := FALSE;
    Zone4_Run := FALSE;
    Sorter_Run := FALSE;
    Pusher1_Extend := FALSE;
    Pusher2_Extend := FALSE;
    Lane1_Run := FALSE;
    Box_Ready := FALSE;
    Horn := FALSE;
ELSE
    InfeedA_Run := (Running AND ((MergeSrc = 1) OR NOT PE_InfeedA))
                   OR ((State = 5) AND Jog_PB AND (Jog_Select = 1));
    InfeedB_Run := (Running AND ((MergeSrc = 2) OR NOT PE_InfeedB))
                   OR ((State = 5) AND Jog_PB AND (Jog_Select = 2));
    Zone1_Run := Running AND ((Occ[1] AND NOT PE_Zone1) OR Mov[1]);
    Zone2_Run := Running AND ((Occ[2] AND NOT PE_Zone2) OR Mov[2]);
    Zone3_Run := Running AND ((Occ[3] AND NOT PE_Zone3) OR Mov[3]);
    Zone4_Run := Running AND ((Occ[4] AND NOT PE_Zone4 AND NOT Mov[4]) OR (Mov[4] AND SorterRunCmd));
    Sorter_Run := SorterRunCmd;
    Pusher1_Extend := (P1Phase = 2) AND (Running OR Stopping);
    Pusher2_Extend := (P2Phase = 2) AND (Running OR Stopping);
    Lane1_Run := Lane1RunCmd;
    Box_Ready := Running AND Robot_Ready AND BoxAtPick AND NOT Robot_Pick_Done;
    Horn := (State = 1);
END_IF;

Lamp_Green := NOT Faulted AND ((State = 1) OR (State = 2) OR (State = 3));
Lamp_Amber := NOT Faulted AND ((State = 0) OR (State = 5));
Lamp_Red := Faulted;
Lamp_Blue := Lane1Full OR Lane2IsFull OR Reject_Full;

Machine_State := State;
IF NOT Faulted THEN
    Fault_Code := 0;
END_IF;

END_FUNCTION_BLOCK
```