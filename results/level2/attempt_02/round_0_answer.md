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
    FirstScanDone : BOOL := FALSE;
    StartPrev : BOOL;
    P1EyePrev : BOOL;
    P2EyePrev : BOOL;
    RejPrev : BOOL;
    PickDonePrev : BOOL;
    StartEdge : BOOL;
    P1EyeEdge : BOOL;
    P2EyeEdge : BOOL;
    RejEdge : BOOL;
    PickDoneEdge : BOOL;

    FaultLatched : BOOL := FALSE;
    NewFault : INT;

    (* zone tracking *)
    Occ : ARRAY[1..4] OF BOOL;      (* zone owns a box (in it or on its way in) *)
    Xfer : ARRAY[1..3] OF BOOL;     (* transfer zone n -> zone n+1 in progress *)
    PEz : ARRAY[1..4] OF BOOL;
    MergeA : BOOL;
    MergeB : BOOL;
    LastMerge : INT := 0;           (* 0 none yet, 1 = A, 2 = B *)
    Rel4 : BOOL;                    (* zone 4 box being inducted onto sorter *)
    SeenEntry : BOOL;
    Dest4 : INT := -1;              (* -1 unknown, 0 reject, 1 lane 1, 2 lane 2 *)

    (* sorter FIFO: oldest first. Stage: 0 before P1, 1 at P1 (held), 2 between P1/P2,
       3 at P2 (held), 4 after P2 *)
    QDest : ARRAY[1..8] OF INT;
    QStage : ARRAY[1..8] OF INT;
    QN : INT := 0;

    P1Step : INT := 0;              (* 0 idle, 1 box held, 2 extending, 3 retracting *)
    P2Step : INT := 0;
    Lane1Full : BOOL := FALSE;

    Running : BOOL;
    SorterOK : BOOL;
    CanGo : BOOL;
    i : INT;
    k : INT;

    tStart : TON;
    tNoRead : TON;
    tReroute4 : TON;
    tLane1 : TON;
    tJamInA : TON;
    tJamInB : TON;
    tJamZ1 : TON;
    tJamZ2 : TON;
    tJamZ3 : TON;
    tJamZ4 : TON;
    tJamP1 : TON;
    tJamP2 : TON;
    tJamRej : TON;
    tP1Ext : TON;
    tP1Ret : TON;
    tP2Ext : TON;
    tP2Ret : TON;
    tP1Both : TON;
    tP2Both : TON;
    tRobot : TON;
END_VAR

(* ---------------- first scan ---------------- *)
IF NOT FirstScanDone THEN
    FirstScanDone := TRUE;
    StartPrev := Start_PB;
    P1EyePrev := PE_Pusher1;
    P2EyePrev := PE_Pusher2;
    RejPrev := PE_Reject;
    PickDonePrev := Robot_Pick_Done;
    IF Mode_Auto THEN
        Machine_State := 0;
    ELSE
        Machine_State := 5;
    END_IF;
END_IF;

(* ---------------- edges ---------------- *)
StartEdge := Start_PB AND NOT StartPrev;
StartPrev := Start_PB;
P1EyeEdge := PE_Pusher1 AND NOT P1EyePrev;
P1EyePrev := PE_Pusher1;
P2EyeEdge := PE_Pusher2 AND NOT P2EyePrev;
P2EyePrev := PE_Pusher2;
RejEdge := PE_Reject AND NOT RejPrev;
RejPrev := PE_Reject;
PickDoneEdge := Robot_Pick_Done AND NOT PickDonePrev;
PickDonePrev := Robot_Pick_Done;

IF PickDoneEdge THEN
    Count_Lane1 := Count_Lane1 + 1;
END_IF;

PEz[1] := PE_Zone1;
PEz[2] := PE_Zone2;
PEz[3] := PE_Zone3;
PEz[4] := PE_Zone4;

(* ---------------- fault timers (previous scan outputs) ---------------- *)
tJamInA(IN := PE_InfeedA AND InfeedA_Run, PT := T#4s);
tJamInB(IN := PE_InfeedB AND InfeedB_Run, PT := T#4s);
tJamZ1(IN := PE_Zone1 AND Zone1_Run, PT := T#4s);
tJamZ2(IN := PE_Zone2 AND Zone2_Run, PT := T#4s);
tJamZ3(IN := PE_Zone3 AND Zone3_Run, PT := T#4s);
tJamZ4(IN := PE_Zone4 AND Zone4_Run, PT := T#4s);
tJamP1(IN := PE_Pusher1 AND Sorter_Run, PT := T#4s);
tJamP2(IN := PE_Pusher2 AND Sorter_Run, PT := T#4s);
tJamRej(IN := PE_Reject AND Sorter_Run, PT := T#4s);
tP1Ext(IN := Pusher1_Extend AND NOT Pusher1_Extended, PT := T#1s);
tP1Ret(IN := (NOT Pusher1_Extend) AND NOT Pusher1_Retracted, PT := T#1s);
tP2Ext(IN := Pusher2_Extend AND NOT Pusher2_Extended, PT := T#1s);
tP2Ret(IN := (NOT Pusher2_Extend) AND NOT Pusher2_Retracted, PT := T#1s);
tP1Both(IN := Pusher1_Retracted AND Pusher1_Extended, PT := T#100ms);
tP2Both(IN := Pusher2_Retracted AND Pusher2_Extended, PT := T#100ms);
tRobot(IN := Robot_In_Zone, PT := T#8s);

(* ---------------- reset ---------------- *)
IF FaultLatched AND Reset_PB AND EStop_OK AND Guard_Sorter_Closed AND Guard_Robot_Closed
   AND NOT (Pusher1_Retracted AND Pusher1_Extended)
   AND NOT (Pusher2_Retracted AND Pusher2_Extended)
   AND NOT Robot_Fault AND NOT Robot_In_Zone THEN
    FaultLatched := FALSE;
    Fault_Code := 0;
    IF Mode_Auto THEN
        Machine_State := 0;
    ELSE
        Machine_State := 5;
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

IF NewFault <> 0 THEN
    IF NOT FaultLatched THEN
        FaultLatched := TRUE;
        Fault_Code := NewFault;
    ELSIF NewFault = 1 THEN
        Fault_Code := 1;
    END_IF;
END_IF;
IF FaultLatched THEN
    Machine_State := 4;
END_IF;

(* ---------------- state machine ---------------- *)
IF NOT FaultLatched THEN
    CASE Machine_State OF
        0:
            IF NOT Mode_Auto THEN
                Machine_State := 5;
            ELSIF StartEdge AND Stop_PB AND EStop_OK AND Guard_Sorter_Closed AND Guard_Robot_Closed THEN
                Machine_State := 1;
            END_IF;
        1:
            IF NOT Mode_Auto THEN
                Machine_State := 5;
            ELSIF NOT Stop_PB THEN
                Machine_State := 0;
            END_IF;
        2:
            IF (NOT Stop_PB) OR (NOT Mode_Auto) THEN
                Machine_State := 3;
            END_IF;
        3:
            IF P1Step <> 2 AND P1Step <> 3 AND P2Step <> 2 AND P2Step <> 3
               AND Pusher1_Retracted AND Pusher2_Retracted THEN
                IF Mode_Auto THEN
                    Machine_State := 0;
                ELSE
                    Machine_State := 5;
                END_IF;
            END_IF;
        5:
            IF Mode_Auto THEN
                Machine_State := 0;
            END_IF;
    ELSE
        Machine_State := 0;
    END_CASE;
END_IF;

tStart(IN := (Machine_State = 1), PT := T#3s);
IF Machine_State = 1 AND tStart.Q THEN
    Machine_State := 2;
END_IF;

Running := (Machine_State = 2);

(* ---------------- scanner ---------------- *)
IF Scan_Done AND NOT Rel4 AND Dest4 < 0 THEN
    IF Scan_Code = 1 OR Scan_Code = 2 THEN
        Dest4 := Scan_Code;
    ELSE
        Dest4 := 0;
    END_IF;
END_IF;
tNoRead(IN := PE_Zone4 AND NOT Rel4 AND Dest4 < 0, PT := T#500ms);
IF tNoRead.Q AND Dest4 < 0 THEN
    Dest4 := 0;
END_IF;

(* ---------------- completions of moves ---------------- *)
IF MergeA AND NOT PE_InfeedA THEN
    MergeA := FALSE;
END_IF;
IF MergeB AND NOT PE_InfeedB THEN
    MergeB := FALSE;
END_IF;
FOR i := 1 TO 3 DO
    IF Xfer[i] AND NOT PEz[i] THEN
        Xfer[i] := FALSE;
        Occ[i] := FALSE;
    END_IF;
END_FOR;
IF Rel4 THEN
    IF PE_Sorter_Entry THEN
        SeenEntry := TRUE;
    ELSIF SeenEntry THEN
        Rel4 := FALSE;
        SeenEntry := FALSE;
        Occ[4] := FALSE;
    END_IF;
END_IF;
(* untracked box seen at a zone eye: take it over *)
FOR i := 1 TO 4 DO
    IF PEz[i] AND NOT Occ[i] THEN
        Occ[i] := TRUE;
    END_IF;
END_FOR;

(* ---------------- sorter eye events ---------------- *)
IF P1EyeEdge THEN
    k := 0;
    FOR i := 1 TO QN DO
        IF k = 0 AND QStage[i] = 0 THEN
            k := i;
        END_IF;
    END_FOR;
    IF k > 0 THEN
        IF QDest[k] = 1 AND P1Step = 0 THEN
            QStage[k] := 1;
            P1Step := 1;
        ELSE
            QStage[k] := 2;
        END_IF;
    END_IF;
END_IF;

IF P2EyeEdge THEN
    k := 0;
    FOR i := 1 TO QN DO
        IF k = 0 AND QStage[i] = 2 THEN
            k := i;
        END_IF;
    END_FOR;
    IF k > 0 THEN
        IF QDest[k] = 2 AND P2Step = 0 THEN
            QStage[k] := 3;
            P2Step := 1;
        ELSE
            QStage[k] := 4;
        END_IF;
    END_IF;
END_IF;

IF RejEdge THEN
    Count_Reject := Count_Reject + 1;
    k := 0;
    FOR i := 1 TO QN DO
        IF k = 0 AND QStage[i] = 4 THEN
            k := i;
        END_IF;
    END_FOR;
    IF k > 0 THEN
        FOR i := k TO QN - 1 DO
            QDest[i] := QDest[i + 1];
            QStage[i] := QStage[i + 1];
        END_FOR;
        QN := QN - 1;
    END_IF;
END_IF;

(* ---------------- lane 1 full ---------------- *)
tLane1(IN := PE_Lane1_Entry AND Lane1_Run, PT := T#2s);
IF tLane1.Q THEN
    Lane1Full := TRUE;
END_IF;
IF NOT PE_Lane1_Entry THEN
    Lane1Full := FALSE;
END_IF;

(* ---------------- pusher 1 sequence ---------------- *)
CASE P1Step OF
    1:
        IF Lane1Full THEN
            k := 0;
            FOR i := 1 TO QN DO
                IF k = 0 AND QStage[i] = 1 THEN
                    k := i;
                END_IF;
            END_FOR;
            IF k > 0 THEN
                QStage[k] := 2;
                QDest[k] := 0;
            END_IF;
            Count_Rerouted := Count_Rerouted + 1;
            P1Step := 0;
        ELSIF Running AND NOT PE_Lane1_Entry AND NOT Robot_In_Zone THEN
            P1Step := 2;
        END_IF;
    2:
        IF Pusher1_Extended THEN
            k := 0;
            FOR i := 1 TO QN DO
                IF k = 0 AND QStage[i] = 1 THEN
                    k := i;
                END_IF;
            END_FOR;
            IF k > 0 THEN
                FOR i := k TO QN - 1 DO
                    QDest[i] := QDest[i + 1];
                    QStage[i] := QStage[i + 1];
                END_FOR;
                QN := QN - 1;
            END_IF;
            P1Step := 3;
        ELSIF FaultLatched OR NOT (Machine_State = 2 OR Machine_State = 3) THEN
            P1Step := 1;   (* push interrupted: redo it after restart *)
        END_IF;
    3:
        IF Pusher1_Retracted THEN
            P1Step := 0;
        END_IF;
ELSE
    P1Step := 0;
END_CASE;

(* ---------------- pusher 2 sequence ---------------- *)
CASE P2Step OF
    1:
        IF Lane2_Full THEN
            k := 0;
            FOR i := 1 TO QN DO
                IF k = 0 AND QStage[i] = 3 THEN
                    k := i;
                END_IF;
            END_FOR;
            IF k > 0 THEN
                QStage[k] := 4;
                QDest[k] := 0;
            END_IF;
            Count_Rerouted := Count_Rerouted + 1;
            P2Step := 0;
        ELSIF Running THEN
            P2Step := 2;
        END_IF;
    2:
        IF Pusher2_Extended THEN
            k := 0;
            FOR i := 1 TO QN DO
                IF k = 0 AND QStage[i] = 3 THEN
                    k := i;
                END_IF;
            END_FOR;
            IF k > 0 THEN
                FOR i := k TO QN - 1 DO
                    QDest[i] := QDest[i + 1];
                    QStage[i] := QStage[i + 1];
                END_FOR;
                QN := QN - 1;
            END_IF;
            Count_Lane2 := Count_Lane2 + 1;
            P2Step := 3;
        ELSIF FaultLatched OR NOT (Machine_State = 2 OR Machine_State = 3) THEN
            P2Step := 1;
        END_IF;
    3:
        IF Pusher2_Retracted THEN
            P2Step := 0;
        END_IF;
ELSE
    P2Step := 0;
END_CASE;

(* ---------------- zone 4 reroute after 15 s lane full ---------------- *)
tReroute4(IN := Running AND Occ[4] AND PE_Zone4 AND NOT Rel4
                AND ((Dest4 = 1 AND Lane1Full) OR (Dest4 = 2 AND Lane2_Full)),
          PT := T#15s);
IF tReroute4.Q AND (Dest4 = 1 OR Dest4 = 2) THEN
    Dest4 := 0;
    Count_Rerouted := Count_Rerouted + 1;
END_IF;

SorterOK := Running AND P1Step = 0 AND P2Step = 0 AND Pusher1_Retracted AND Pusher2_Retracted;

(* ---------------- start new moves (RUNNING only) ---------------- *)
IF Running THEN
    (* induction onto sorter *)
    IF Occ[4] AND PE_Zone4 AND NOT Rel4 AND Dest4 >= 0 AND SorterOK AND QN < 8 THEN
        CanGo := FALSE;
        IF Dest4 = 1 THEN
            CanGo := NOT Lane1Full;
        ELSIF Dest4 = 2 THEN
            CanGo := NOT Lane2_Full;
        ELSE
            CanGo := NOT Reject_Full;
        END_IF;
        IF CanGo THEN
            Rel4 := TRUE;
            SeenEntry := FALSE;
            QN := QN + 1;
            QDest[QN] := Dest4;
            QStage[QN] := 0;
            Dest4 := -1;
        END_IF;
    END_IF;

    (* zone to zone transfers, downstream first *)
    FOR i := 3 TO 1 BY -1 DO
        IF Occ[i] AND PEz[i] AND NOT Xfer[i] AND NOT Occ[i + 1] THEN
            Xfer[i] := TRUE;
            Occ[i + 1] := TRUE;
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

(* ---------------- outputs ---------------- *)
InfeedA_Run := FALSE;
InfeedB_Run := FALSE;
Zone1_Run := FALSE;
Zone2_Run := FALSE;
Zone3_Run := FALSE;
Zone4_Run := FALSE;
Sorter_Run := FALSE;
Lane1_Run := FALSE;
Box_Ready := FALSE;

IF Running THEN
    InfeedA_Run := MergeA OR NOT PE_InfeedA;
    InfeedB_Run := MergeB OR NOT PE_InfeedB;
    Zone1_Run := MergeA OR MergeB OR Xfer[1] OR (Occ[1] AND NOT PE_Zone1);
    Zone2_Run := Xfer[1] OR Xfer[2] OR (Occ[2] AND NOT PE_Zone2);
    Zone3_Run := Xfer[2] OR Xfer[3] OR (Occ[3] AND NOT PE_Zone3);
    Sorter_Run := SorterOK;
    Zone4_Run := Xfer[3] OR (Occ[4] AND NOT PE_Zone4 AND NOT Rel4) OR (Rel4 AND SorterOK);
    Lane1_Run := NOT Robot_In_Zone;
    Box_Ready := Robot_Ready AND PE_Pick AND NOT Robot_Pick_Done;
ELSIF Machine_State = 5 AND NOT FaultLatched AND Jog_PB THEN
    IF Jog_Select = 1 THEN
        InfeedA_Run := TRUE;
    ELSIF Jog_Select = 2 THEN
        InfeedB_Run := TRUE;
    ELSIF Jog_Select = 3 THEN
        Lane1_Run := NOT Robot_In_Zone;
    END_IF;
END_IF;

Pusher1_Extend := (P1Step = 2) AND (Machine_State = 2 OR Machine_State = 3) AND NOT FaultLatched;
Pusher2_Extend := (P2Step = 2) AND (Machine_State = 2 OR Machine_State = 3) AND NOT FaultLatched;

Horn := (Machine_State = 1) AND NOT FaultLatched;
Lamp_Green := (Machine_State = 1) OR (Machine_State = 2) OR (Machine_State = 3);
Lamp_Amber := (Machine_State = 0) OR (Machine_State = 5);
Lamp_Red := (Machine_State = 4);
Lamp_Blue := Lane1Full OR Lane2_Full OR Reject_Full;

END_FUNCTION_BLOCK
```