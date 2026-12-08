```st
(* ======================================================================
   Packaging cell PC-2, Line 4 - CellControl
   Basis: URS v1.2, I/O list rev C, pre-FAT minutes 2026-11-18 (approved),
          e-mail M. Keller 2026-11-25.
   Applied changes:
     - I/O rev C: PE_Pick TRUE = beam clear (no box at pick position)
                  Lane2_Full TRUE = chute NOT full (NC wiring)
     - Scan_Code 3 (PF-7) -> lane 2 (minutes item 2)
     - Reroute hold at Zone 4 = 12 s (e-mail item 1, replaces minutes item 3)
     - Jam time zone eyes 6 s, other eyes 4 s (minutes item 4)
     - Robot timeout (fault 9) = 10 s (e-mail item 2)
   Not applied: horn 5 s request (L. Ferri, maintenance) - not confirmed by
   the project manager; horn stays 3 s per URS. Passed on to M. Keller.
   ====================================================================== *)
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
    (* machine state: 0 STOPPED, 1 STARTING, 2 RUNNING, 3 STOPPING, 4 FAULTED, 5 MANUAL *)
    St : INT := 0;

    (* edge memories *)
    StartPrev : BOOL := TRUE;      (* Start held at power-up must not start *)
    ResetPrev : BOOL := TRUE;
    PickDonePrev : BOOL := TRUE;
    Zone4Prev : BOOL := FALSE;
    P1EyePrev : BOOL := FALSE;
    P2EyePrev : BOOL := FALSE;
    RejPrev : BOOL := FALSE;
    StartEdge : BOOL;
    ResetEdge : BOOL;
    PickDoneEdge : BOOL;
    Zone4Rise : BOOL;
    P1Rise : BOOL;
    P2Rise : BOOL;
    RejRise : BOOL;

    (* conditioned signals (I/O list rev C) *)
    Lane2IsFull : BOOL;
    BoxAtPick : BOOL;
    Lane1Full : BOOL;

    (* zone tracking *)
    Occ1 : BOOL;
    Occ2 : BOOL;
    Occ3 : BOOL;
    Occ4 : BOOL;
    Xfer1 : BOOL;                  (* zone 1 -> zone 2 in progress *)
    Xfer2 : BOOL;                  (* zone 2 -> zone 3 in progress *)
    Xfer3 : BOOL;                  (* zone 3 -> zone 4 in progress *)
    MergeSrc : INT := 0;           (* 0 none, 1 infeed A, 2 infeed B *)
    LastMerged : INT := 2;         (* so the very first merge goes to A *)

    (* zone 4 / scanner *)
    Dest4 : INT := 0;              (* 0 unknown, 1 lane 1, 2 lane 2, 3 reject *)
    ScanWait : BOOL;
    Releasing : BOOL;
    SawEntry : BOOL;
    RelOK : BOOL;

    (* sorter tracking queues: QA zone4..P1, QB P1..P2, QC P2..end *)
    QA : ARRAY[1..10] OF INT;
    QB : ARRAY[1..10] OF INT;
    QC : ARRAY[1..10] OF INT;
    QA_N : INT := 0;
    QB_N : INT := 0;
    QC_N : INT := 0;
    d : INT;
    i : INT;

    (* pusher sequences: 0 idle, 1 box waiting, 2 extend, 3 retract *)
    P1St : INT := 0;
    P2St : INT := 0;

    (* faults *)
    NewFault : INT;
    Running : BOOL;

    (* timers *)
    tHorn : TON;
    tScan : TON;
    tReroute : TON;
    tLane1Full : TON;
    tP1Ext : TON;
    tP1Ret : TON;
    tP2Ext : TON;
    tP2Ret : TON;
    tP1Both : TON;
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

(* ---------------- signal conditioning (I/O list rev C) ---------------- *)
Lane2IsFull := NOT Lane2_Full;     (* NC wired: TRUE = chute not full *)
BoxAtPick := NOT PE_Pick;          (* dark-on, NC: TRUE = beam clear *)

(* ---------------- edges ---------------- *)
StartEdge := Start_PB AND NOT StartPrev;
StartPrev := Start_PB;
ResetEdge := Reset_PB AND NOT ResetPrev;
ResetPrev := Reset_PB;
PickDoneEdge := Robot_Pick_Done AND NOT PickDonePrev;
PickDonePrev := Robot_Pick_Done;
Zone4Rise := PE_Zone4 AND NOT Zone4Prev;
Zone4Prev := PE_Zone4;
P1Rise := PE_Pusher1 AND NOT P1EyePrev;
P1EyePrev := PE_Pusher1;
P2Rise := PE_Pusher2 AND NOT P2EyePrev;
P2EyePrev := PE_Pusher2;
RejRise := PE_Reject AND NOT RejPrev;
RejPrev := PE_Reject;

(* ---------------- counters in any state ---------------- *)
IF PickDoneEdge THEN
    Count_Lane1 := Count_Lane1 + 1;
END_IF;
IF RejRise THEN
    Count_Reject := Count_Reject + 1;
    IF QC_N > 0 THEN
        FOR i := 1 TO QC_N - 1 DO
            QC[i] := QC[i + 1];
        END_FOR;
        QC_N := QC_N - 1;
    END_IF;
END_IF;

(* ---------------- fault detection (timers use last scan's outputs) ---------------- *)
tJamInA(IN := PE_InfeedA AND InfeedA_Run, PT := T#4s);
tJamInB(IN := PE_InfeedB AND InfeedB_Run, PT := T#4s);
tJamZ1(IN := PE_Zone1 AND Zone1_Run, PT := T#6s);
tJamZ2(IN := PE_Zone2 AND Zone2_Run, PT := T#6s);
tJamZ3(IN := PE_Zone3 AND Zone3_Run, PT := T#6s);
tJamZ4(IN := PE_Zone4 AND Zone4_Run, PT := T#6s);
tJamP1(IN := PE_Pusher1 AND Sorter_Run, PT := T#4s);
tJamP2(IN := PE_Pusher2 AND Sorter_Run, PT := T#4s);
tJamRej(IN := PE_Reject AND Sorter_Run, PT := T#4s);

tP1Ext(IN := Pusher1_Extend AND NOT Pusher1_Extended, PT := T#1s);
tP1Ret(IN := (P1St = 3) AND NOT Pusher1_Retracted AND (St <> 4), PT := T#1s);
tP2Ext(IN := Pusher2_Extend AND NOT Pusher2_Extended, PT := T#1s);
tP2Ret(IN := (P2St = 3) AND NOT Pusher2_Retracted AND (St <> 4), PT := T#1s);
tP1Both(IN := Pusher1_Retracted AND Pusher1_Extended, PT := T#100ms);
tP2Both(IN := Pusher2_Retracted AND Pusher2_Extended, PT := T#100ms);
tRobot(IN := Robot_In_Zone, PT := T#10s);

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
    IF (Fault_Code = 0) OR (NewFault = 1) THEN
        Fault_Code := NewFault;
    END_IF;
    St := 4;
ELSIF (St = 4) AND ResetEdge
      AND NOT (Pusher1_Retracted AND Pusher1_Extended)
      AND NOT (Pusher2_Retracted AND Pusher2_Extended)
      AND NOT Robot_In_Zone THEN
    Fault_Code := 0;
    IF Mode_Auto THEN
        St := 0;
    ELSE
        St := 5;
    END_IF;
END_IF;

(* ---------------- machine state transitions ---------------- *)
CASE St OF
    0:  (* STOPPED *)
        IF NOT Mode_Auto THEN
            St := 5;
        ELSIF StartEdge AND (Fault_Code = 0) AND Stop_PB AND EStop_OK
              AND Guard_Sorter_Closed AND Guard_Robot_Closed THEN
            St := 1;
        END_IF;
    1:  (* STARTING *)
        IF NOT Mode_Auto THEN
            St := 5;
        ELSIF NOT Stop_PB THEN
            St := 0;
        ELSIF tHorn.Q THEN
            St := 2;
        END_IF;
    2:  (* RUNNING *)
        IF (NOT Stop_PB) OR (NOT Mode_Auto) THEN
            St := 3;
        END_IF;
    3:  (* STOPPING: wait until no push in progress and both pushers home *)
        IF (P1St <= 1) AND (P2St <= 1) AND Pusher1_Retracted AND Pusher2_Retracted THEN
            IF Mode_Auto THEN
                St := 0;
            ELSE
                St := 5;
            END_IF;
        END_IF;
    5:  (* MANUAL *)
        IF Mode_Auto THEN
            St := 0;
        END_IF;
END_CASE;

tHorn(IN := (St = 1), PT := T#3s);
Running := (St = 2);

(* ---------------- tracking updates (any state) ---------------- *)
(* a box seen at a zone eye always belongs to that zone *)
IF PE_Zone1 THEN Occ1 := TRUE; END_IF;
IF PE_Zone2 THEN Occ2 := TRUE; END_IF;
IF PE_Zone3 THEN Occ3 := TRUE; END_IF;
IF PE_Zone4 THEN Occ4 := TRUE; END_IF;

(* merge completion *)
IF (MergeSrc = 1) AND NOT PE_InfeedA THEN
    MergeSrc := 0;
    LastMerged := 1;
ELSIF (MergeSrc = 2) AND NOT PE_InfeedB THEN
    MergeSrc := 0;
    LastMerged := 2;
END_IF;

(* zone transfer completion *)
IF Xfer1 AND NOT PE_Zone1 THEN
    Xfer1 := FALSE;
    Occ1 := FALSE;
END_IF;
IF Xfer2 AND NOT PE_Zone2 THEN
    Xfer2 := FALSE;
    Occ2 := FALSE;
END_IF;
IF Xfer3 AND NOT PE_Zone3 THEN
    Xfer3 := FALSE;
    Occ3 := FALSE;
END_IF;

(* release onto sorter completion: sorter entry eye on, then off *)
IF Releasing THEN
    IF PE_Sorter_Entry THEN
        SawEntry := TRUE;
    ELSIF SawEntry THEN
        Releasing := FALSE;
        SawEntry := FALSE;
        Occ4 := FALSE;
    END_IF;
END_IF;

(* scanner: works in every state *)
IF Zone4Rise AND NOT Releasing THEN
    Dest4 := 0;
    ScanWait := TRUE;
END_IF;
IF Scan_Done AND NOT Releasing AND (Dest4 = 0) THEN
    IF Scan_Code = 1 THEN
        Dest4 := 1;
    ELSIF (Scan_Code = 2) OR (Scan_Code = 3) THEN
        Dest4 := 2;
    ELSE
        Dest4 := 3;
    END_IF;
    ScanWait := FALSE;
END_IF;
tScan(IN := ScanWait AND PE_Zone4, PT := T#500ms);
IF tScan.Q AND ScanWait THEN
    IF Dest4 = 0 THEN
        Dest4 := 3;        (* no result within 0.5 s: no read *)
    END_IF;
    ScanWait := FALSE;
END_IF;

(* ---------------- sorter eye events ---------------- *)
IF P1Rise THEN
    IF QA_N > 0 THEN
        d := QA[1];
        FOR i := 1 TO QA_N - 1 DO
            QA[i] := QA[i + 1];
        END_FOR;
        QA_N := QA_N - 1;
    ELSE
        d := 3;
    END_IF;
    IF (d = 1) AND (P1St = 0) THEN
        P1St := 1;                         (* pause sorter in this scan *)
    ELSE
        IF d = 1 THEN d := 3; END_IF;
        IF QB_N < 10 THEN
            QB_N := QB_N + 1;
            QB[QB_N] := d;
        END_IF;
    END_IF;
END_IF;

IF P2Rise THEN
    IF QB_N > 0 THEN
        d := QB[1];
        FOR i := 1 TO QB_N - 1 DO
            QB[i] := QB[i + 1];
        END_FOR;
        QB_N := QB_N - 1;
    ELSE
        d := 3;
    END_IF;
    IF (d = 2) AND (P2St = 0) THEN
        P2St := 1;
    ELSE
        IF QC_N < 10 THEN
            QC_N := QC_N + 1;
            QC[QC_N] := 3;
        END_IF;
    END_IF;
END_IF;

(* ---------------- pusher 1 sequence ---------------- *)
CASE P1St OF
    1:  IF Running THEN
            IF Lane1Full THEN
                Count_Rerouted := Count_Rerouted + 1;
                IF QB_N < 10 THEN
                    QB_N := QB_N + 1;
                    QB[QB_N] := 3;
                END_IF;
                P1St := 0;
            ELSIF NOT PE_Lane1_Entry AND NOT Robot_In_Zone AND Pusher1_Retracted THEN
                P1St := 2;
            END_IF;
        END_IF;
    2:  IF Pusher1_Extended THEN
            P1St := 3;
        END_IF;
    3:  IF Pusher1_Retracted AND NOT Pusher1_Extended THEN
            P1St := 0;
        END_IF;
END_CASE;

(* ---------------- pusher 2 sequence ---------------- *)
CASE P2St OF
    1:  IF Running THEN
            IF Lane2IsFull THEN
                Count_Rerouted := Count_Rerouted + 1;
                IF QC_N < 10 THEN
                    QC_N := QC_N + 1;
                    QC[QC_N] := 3;
                END_IF;
                P2St := 0;
            ELSIF Pusher2_Retracted THEN
                P2St := 2;
            END_IF;
        END_IF;
    2:  IF Pusher2_Extended THEN
            Count_Lane2 := Count_Lane2 + 1;
            P2St := 3;
        END_IF;
    3:  IF Pusher2_Retracted AND NOT Pusher2_Extended THEN
            P2St := 0;
        END_IF;
END_CASE;

(* ---------------- reroute hold at Zone 4 (12 s) ---------------- *)
tReroute(IN := Running AND Occ4 AND PE_Zone4 AND NOT Releasing
               AND (((Dest4 = 1) AND Lane1Full) OR ((Dest4 = 2) AND Lane2IsFull)),
         PT := T#12s);
IF tReroute.Q AND ((Dest4 = 1) OR (Dest4 = 2)) THEN
    Dest4 := 3;
    Count_Rerouted := Count_Rerouted + 1;
END_IF;

(* ---------------- decisions in RUNNING ---------------- *)
IF Running THEN
    (* zone transfers, downstream first *)
    IF Occ3 AND PE_Zone3 AND NOT Xfer3 AND NOT Occ4 THEN
        Xfer3 := TRUE;
        Occ4 := TRUE;
    END_IF;
    IF Occ2 AND PE_Zone2 AND NOT Xfer2 AND NOT Occ3 THEN
        Xfer2 := TRUE;
        Occ3 := TRUE;
    END_IF;
    IF Occ1 AND PE_Zone1 AND NOT Xfer1 AND NOT Occ2 THEN
        Xfer1 := TRUE;
        Occ2 := TRUE;
    END_IF;
    (* merge *)
    IF (MergeSrc = 0) AND NOT Occ1 THEN
        IF PE_InfeedA AND PE_InfeedB THEN
            IF LastMerged = 1 THEN
                MergeSrc := 2;
            ELSE
                MergeSrc := 1;
            END_IF;
        ELSIF PE_InfeedA THEN
            MergeSrc := 1;
        ELSIF PE_InfeedB THEN
            MergeSrc := 2;
        END_IF;
        IF MergeSrc <> 0 THEN
            Occ1 := TRUE;
        END_IF;
    END_IF;
END_IF;

(* sorter *)
Sorter_Run := Running AND (P1St = 0) AND (P2St = 0) AND Pusher1_Retracted AND Pusher2_Retracted;

(* release from Zone 4 onto the sorter *)
IF Sorter_Run AND Occ4 AND PE_Zone4 AND NOT Releasing AND NOT Xfer3 AND (Dest4 <> 0) THEN
    RelOK := ((Dest4 = 1) AND NOT Lane1Full)
          OR ((Dest4 = 2) AND NOT Lane2IsFull)
          OR ((Dest4 = 3) AND NOT Reject_Full);
    IF RelOK THEN
        Releasing := TRUE;
        SawEntry := FALSE;
        IF QA_N < 10 THEN
            QA_N := QA_N + 1;
            QA[QA_N] := Dest4;
        END_IF;
        Dest4 := 0;
        ScanWait := FALSE;
    END_IF;
END_IF;

(* ---------------- outputs ---------------- *)
InfeedA_Run := (Running AND ((MergeSrc = 1) OR NOT PE_InfeedA))
            OR ((St = 5) AND Jog_PB AND (Jog_Select = 1));
InfeedB_Run := (Running AND ((MergeSrc = 2) OR NOT PE_InfeedB))
            OR ((St = 5) AND Jog_PB AND (Jog_Select = 2));
Zone1_Run := Running AND ((MergeSrc <> 0) OR Xfer1 OR (Occ1 AND NOT PE_Zone1));
Zone2_Run := Running AND (Xfer1 OR Xfer2 OR (Occ2 AND NOT PE_Zone2));
Zone3_Run := Running AND (Xfer2 OR Xfer3 OR (Occ3 AND NOT PE_Zone3));
Zone4_Run := Running AND (Xfer3
                          OR (Occ4 AND NOT PE_Zone4 AND NOT Releasing)
                          OR (Releasing AND Sorter_Run));
Pusher1_Extend := (P1St = 2) AND ((St = 2) OR (St = 3));
Pusher2_Extend := (P2St = 2) AND ((St = 2) OR (St = 3));
Lane1_Run := (Running OR ((St = 5) AND Jog_PB AND (Jog_Select = 3))) AND NOT Robot_In_Zone;
Box_Ready := Running AND Robot_Ready AND BoxAtPick AND NOT Robot_Pick_Done;
Horn := (St = 1);

(* lane 1 full detection *)
tLane1Full(IN := PE_Lane1_Entry AND Lane1_Run, PT := T#2s);
IF tLane1Full.Q THEN
    Lane1Full := TRUE;
END_IF;
IF NOT PE_Lane1_Entry THEN
    Lane1Full := FALSE;
END_IF;

Lamp_Green := (St = 1) OR (St = 2) OR (St = 3);
Lamp_Amber := (St = 0) OR (St = 5);
Lamp_Red := (St = 4);
Lamp_Blue := Lane1Full OR Lane2IsFull OR Reject_Full;
Machine_State := St;

END_FUNCTION_BLOCK
```