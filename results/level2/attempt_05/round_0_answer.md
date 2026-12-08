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
    bFirst : BOOL := TRUE;
    bStartPrev : BOOL;
    bStartEdge : BOOL;
    bPickDonePrev : BOOL;
    bRejectPrev : BOOL;
    bP1EyePrev : BOOL;
    bP2EyePrev : BOOL;
    iState : INT := 0;
    bFault : BOOL;
    iFault : INT;
    iNewFault : INT;
    tStarting : TON;
    (* zone tracking: 0 empty, 1 box on its way to the eye, 2 box waiting at the eye, 3 box leaving *)
    aZS : ARRAY[1..4] OF INT;
    aPE : ARRAY[1..4] OF BOOL;
    bMergeA : BOOL;
    bMergeB : BOOL;
    iLastMerge : INT;
    iZ4Dest : INT;              (* 0 unknown, 1 lane 1, 2 lane 2, 3 reject *)
    bZ4SeenEntry : BOOL;
    tScanTimeout : TON;
    tZ4Reroute : TON;
    (* sorter queues: SQ0 entry..pusher1, SQ1 pusher1..pusher2, SQ2 pusher2..end *)
    aSQ0 : ARRAY[1..10] OF INT;
    aSQ1 : ARRAY[1..10] OF INT;
    aSQ2 : ARRAY[1..10] OF INT;
    iN0 : INT;
    iN1 : INT;
    iN2 : INT;
    bAtP1 : BOOL;
    bAtP2 : BOOL;
    iP1Step : INT;              (* 0 idle, 1 extending, 2 retracting *)
    iP2Step : INT;
    bHold : BOOL;
    bSorterOK : BOOL;
    bRunning : BOOL;
    bLane1Full : BOOL;
    bAvail : BOOL;
    bResetOK : BOOL;
    tLane1Full : TON;
    tP1Ext : TON;
    tP1Ret : TON;
    tP2Ext : TON;
    tP2Ret : TON;
    tP1Both : TON;
    tP2Both : TON;
    tJamA : TON;
    tJamB : TON;
    tJamZ1 : TON;
    tJamZ2 : TON;
    tJamZ3 : TON;
    tJamZ4 : TON;
    tJamP1 : TON;
    tJamP2 : TON;
    tJamRej : TON;
    tRobotZone : TON;
    i : INT;
    n : INT;
    iDest : INT;
END_VAR

(* ================= first scan ================= *)
IF bFirst THEN
    bStartPrev := Start_PB;
    bPickDonePrev := Robot_Pick_Done;
    bRejectPrev := PE_Reject;
    bP1EyePrev := PE_Pusher1;
    bP2EyePrev := PE_Pusher2;
    IF Mode_Auto THEN
        iState := 0;
    ELSE
        iState := 5;
    END_IF;
    bFirst := FALSE;
END_IF;

(* ================= edges and counters ================= *)
bStartEdge := Start_PB AND NOT bStartPrev;
bStartPrev := Start_PB;

IF Robot_Pick_Done AND NOT bPickDonePrev THEN
    Count_Lane1 := Count_Lane1 + 1;
END_IF;
bPickDonePrev := Robot_Pick_Done;

(* lane 1 full: entry eye on > 2 s while lane 1 running *)
tLane1Full(IN := PE_Lane1_Entry AND Lane1_Run, PT := T#2s);
bLane1Full := tLane1Full.Q;

(* ================= zone tracking (any state) ================= *)
aPE[1] := PE_Zone1;
aPE[2] := PE_Zone2;
aPE[3] := PE_Zone3;
aPE[4] := PE_Zone4;

(* merge completes when the infeed end eye goes off *)
IF bMergeA AND NOT PE_InfeedA THEN
    bMergeA := FALSE;
END_IF;
IF bMergeB AND NOT PE_InfeedB THEN
    bMergeB := FALSE;
END_IF;

(* boxes leaving zones 1..3 *)
FOR n := 1 TO 3 DO
    IF aZS[n] = 3 AND NOT aPE[n] THEN
        aZS[n] := 0;
    END_IF;
END_FOR;

(* box leaving zone 4: must pass the sorter entry eye *)
IF aZS[4] = 3 THEN
    IF PE_Sorter_Entry THEN
        bZ4SeenEntry := TRUE;
    ELSIF bZ4SeenEntry THEN
        aZS[4] := 0;
        bZ4SeenEntry := FALSE;
    END_IF;
END_IF;

(* arrivals at the zone eyes *)
FOR n := 1 TO 4 DO
    IF (aZS[n] = 0 OR aZS[n] = 1) AND aPE[n] THEN
        aZS[n] := 2;
        IF n = 4 THEN
            iZ4Dest := 0;
        END_IF;
    END_IF;
END_FOR;

(* scanner, any state *)
IF Scan_Done THEN
    IF Scan_Code = 1 THEN
        iZ4Dest := 1;
    ELSIF Scan_Code = 2 THEN
        iZ4Dest := 2;
    ELSE
        iZ4Dest := 3;
    END_IF;
END_IF;
tScanTimeout(IN := (aZS[4] = 2) AND PE_Zone4 AND (iZ4Dest = 0), PT := T#500ms);
IF tScanTimeout.Q AND iZ4Dest = 0 THEN
    iZ4Dest := 3;
END_IF;

(* reroute at zone 4 after 15 s of full lane while RUNNING *)
tZ4Reroute(IN := (iState = 2) AND (aZS[4] = 2)
                 AND (((iZ4Dest = 1) AND bLane1Full) OR ((iZ4Dest = 2) AND Lane2_Full)),
           PT := T#15s);
IF tZ4Reroute.Q THEN
    iZ4Dest := 3;
    Count_Rerouted := Count_Rerouted + 1;
END_IF;

(* ================= sorter events (any state) ================= *)
bHold := FALSE;

IF PE_Pusher1 AND NOT bP1EyePrev THEN
    IF iN0 > 0 THEN
        iDest := aSQ0[1];
        FOR i := 1 TO iN0 - 1 DO
            aSQ0[i] := aSQ0[i + 1];
        END_FOR;
        iN0 := iN0 - 1;
    ELSE
        iDest := 3;
    END_IF;
    IF iDest = 1 THEN
        bAtP1 := TRUE;
        bHold := TRUE;
    ELSIF iN1 < 10 THEN
        iN1 := iN1 + 1;
        aSQ1[iN1] := iDest;
    END_IF;
END_IF;
bP1EyePrev := PE_Pusher1;

IF PE_Pusher2 AND NOT bP2EyePrev THEN
    IF iN1 > 0 THEN
        iDest := aSQ1[1];
        FOR i := 1 TO iN1 - 1 DO
            aSQ1[i] := aSQ1[i + 1];
        END_FOR;
        iN1 := iN1 - 1;
    ELSE
        iDest := 3;
    END_IF;
    IF iDest = 2 THEN
        bAtP2 := TRUE;
        bHold := TRUE;
    ELSIF iN2 < 10 THEN
        iN2 := iN2 + 1;
        aSQ2[iN2] := iDest;
    END_IF;
END_IF;
bP2EyePrev := PE_Pusher2;

IF PE_Reject AND NOT bRejectPrev THEN
    Count_Reject := Count_Reject + 1;
    IF iN2 > 0 THEN
        FOR i := 1 TO iN2 - 1 DO
            aSQ2[i] := aSQ2[i + 1];
        END_FOR;
        iN2 := iN2 - 1;
    END_IF;
END_IF;
bRejectPrev := PE_Reject;

(* pusher step progress from sensors (any state) *)
IF iP1Step = 1 AND Pusher1_Extended THEN
    iP1Step := 2;
    bAtP1 := FALSE;
ELSIF iP1Step = 2 AND Pusher1_Retracted AND NOT Pusher1_Extended THEN
    iP1Step := 0;
END_IF;
IF iP2Step = 1 AND Pusher2_Extended THEN
    iP2Step := 2;
    bAtP2 := FALSE;
    Count_Lane2 := Count_Lane2 + 1;
ELSIF iP2Step = 2 AND Pusher2_Retracted AND NOT Pusher2_Extended THEN
    iP2Step := 0;
END_IF;

(* ================= machine state ================= *)
CASE iState OF
0: (* STOPPED *)
    IF NOT Mode_Auto THEN
        iState := 5;
    ELSIF bStartEdge AND Stop_PB AND EStop_OK AND Guard_Sorter_Closed
          AND Guard_Robot_Closed AND NOT bFault THEN
        iState := 1;
    END_IF;
1: (* STARTING *)
    IF NOT Stop_PB THEN
        iState := 0;
    ELSIF NOT Mode_Auto THEN
        iState := 5;
    ELSIF tStarting.Q THEN
        iState := 2;
    END_IF;
2: (* RUNNING *)
    IF (NOT Stop_PB) OR (NOT Mode_Auto) THEN
        iState := 3;
    END_IF;
3: (* STOPPING *)
    IF iP1Step = 0 AND iP2Step = 0 AND Pusher1_Retracted AND Pusher2_Retracted THEN
        IF Mode_Auto THEN
            iState := 0;
        ELSE
            iState := 5;
        END_IF;
    END_IF;
4: (* FAULTED *)
    bResetOK := EStop_OK AND Guard_Sorter_Closed AND Guard_Robot_Closed
                AND NOT (Pusher1_Retracted AND Pusher1_Extended)
                AND NOT (Pusher2_Retracted AND Pusher2_Extended)
                AND NOT Robot_Fault AND NOT Robot_In_Zone;
    IF Reset_PB AND bResetOK THEN
        bFault := FALSE;
        iFault := 0;
        IF Mode_Auto THEN
            iState := 0;
        ELSE
            iState := 5;
        END_IF;
    END_IF;
5: (* MANUAL *)
    IF Mode_Auto THEN
        iState := 0;
    END_IF;
ELSE
    iState := 0;
END_CASE;

tStarting(IN := iState = 1, PT := T#3s);
bRunning := (iState = 2) AND NOT bFault;

(* ================= decisions in RUNNING ================= *)
IF bRunning THEN
    (* zone to zone transfers *)
    FOR n := 3 TO 1 BY -1 DO
        IF aZS[n] = 2 AND aZS[n + 1] = 0 THEN
            aZS[n] := 3;
            aZS[n + 1] := 1;
        END_IF;
    END_FOR;

    (* merge onto zone 1 *)
    IF aZS[1] = 0 AND NOT bMergeA AND NOT bMergeB THEN
        IF PE_InfeedA AND PE_InfeedB THEN
            IF iLastMerge = 1 THEN
                bMergeB := TRUE;
                iLastMerge := 2;
            ELSE
                bMergeA := TRUE;
                iLastMerge := 1;
            END_IF;
            aZS[1] := 1;
        ELSIF PE_InfeedA THEN
            bMergeA := TRUE;
            iLastMerge := 1;
            aZS[1] := 1;
        ELSIF PE_InfeedB THEN
            bMergeB := TRUE;
            iLastMerge := 2;
            aZS[1] := 1;
        END_IF;
    END_IF;

    (* pusher 1 *)
    IF bAtP1 AND iP1Step = 0 THEN
        IF bLane1Full THEN
            bAtP1 := FALSE;
            Count_Rerouted := Count_Rerouted + 1;
            IF iN1 < 10 THEN
                iN1 := iN1 + 1;
                aSQ1[iN1] := 3;
            END_IF;
        ELSIF NOT PE_Lane1_Entry AND NOT Robot_In_Zone AND Pusher1_Retracted THEN
            iP1Step := 1;
        END_IF;
    END_IF;

    (* pusher 2 *)
    IF bAtP2 AND iP2Step = 0 THEN
        IF Lane2_Full THEN
            bAtP2 := FALSE;
            Count_Rerouted := Count_Rerouted + 1;
            IF iN2 < 10 THEN
                iN2 := iN2 + 1;
                aSQ2[iN2] := 3;
            END_IF;
        ELSIF Pusher2_Retracted THEN
            iP2Step := 1;
        END_IF;
    END_IF;
END_IF;

bSorterOK := bRunning AND NOT bAtP1 AND NOT bAtP2 AND (iP1Step = 0) AND (iP2Step = 0)
             AND Pusher1_Retracted AND Pusher2_Retracted
             AND NOT Pusher1_Extended AND NOT Pusher2_Extended AND NOT bHold;

(* release from zone 4 onto the sorter *)
IF bSorterOK AND aZS[4] = 2 AND iZ4Dest <> 0 THEN
    IF iZ4Dest = 1 THEN
        bAvail := NOT bLane1Full;
    ELSIF iZ4Dest = 2 THEN
        bAvail := NOT Lane2_Full;
    ELSE
        bAvail := NOT Reject_Full;
    END_IF;
    IF bAvail THEN
        aZS[4] := 3;
        bZ4SeenEntry := FALSE;
        IF iN0 < 10 THEN
            iN0 := iN0 + 1;
            aSQ0[iN0] := iZ4Dest;
        END_IF;
        iZ4Dest := 0;
    END_IF;
END_IF;

(* ================= outputs (before fault override) ================= *)
InfeedA_Run := FALSE;
InfeedB_Run := FALSE;
Zone1_Run := FALSE;
Zone2_Run := FALSE;
Zone3_Run := FALSE;
Zone4_Run := FALSE;
Sorter_Run := FALSE;
Lane1_Run := FALSE;
Box_Ready := FALSE;

IF bRunning THEN
    InfeedA_Run := (NOT PE_InfeedA) OR bMergeA;
    InfeedB_Run := (NOT PE_InfeedB) OR bMergeB;
    Zone1_Run := (aZS[1] = 1) OR (aZS[1] = 3);
    Zone2_Run := (aZS[2] = 1) OR (aZS[2] = 3);
    Zone3_Run := (aZS[3] = 1) OR (aZS[3] = 3);
    Zone4_Run := (aZS[4] = 1) OR ((aZS[4] = 3) AND bSorterOK);
    Sorter_Run := bSorterOK;
    Lane1_Run := NOT Robot_In_Zone;
    Box_Ready := Robot_Ready AND PE_Pick AND NOT Robot_Pick_Done;
ELSIF iState = 5 AND NOT bFault THEN
    IF Jog_PB THEN
        IF Jog_Select = 1 THEN
            InfeedA_Run := TRUE;
        ELSIF Jog_Select = 2 THEN
            InfeedB_Run := TRUE;
        ELSIF Jog_Select = 3 THEN
            Lane1_Run := NOT Robot_In_Zone;
        END_IF;
    END_IF;
END_IF;

Pusher1_Extend := ((iState = 2) OR (iState = 3)) AND (iP1Step = 1) AND NOT bFault;
Pusher2_Extend := ((iState = 2) OR (iState = 3)) AND (iP2Step = 1) AND NOT bFault;
Horn := (iState = 1);

(* ================= fault detection ================= *)
tP1Ext(IN := Pusher1_Extend AND NOT Pusher1_Extended, PT := T#1s);
tP1Ret(IN := (iP1Step = 2) AND NOT Pusher1_Extend AND NOT Pusher1_Retracted, PT := T#1s);
tP2Ext(IN := Pusher2_Extend AND NOT Pusher2_Extended, PT := T#1s);
tP2Ret(IN := (iP2Step = 2) AND NOT Pusher2_Extend AND NOT Pusher2_Retracted, PT := T#1s);
tP1Both(IN := Pusher1_Retracted AND Pusher1_Extended, PT := T#100ms);
tP2Both(IN := Pusher2_Retracted AND Pusher2_Extended, PT := T#100ms);
tJamA(IN := PE_InfeedA AND InfeedA_Run, PT := T#4s);
tJamB(IN := PE_InfeedB AND InfeedB_Run, PT := T#4s);
tJamZ1(IN := PE_Zone1 AND Zone1_Run, PT := T#4s);
tJamZ2(IN := PE_Zone2 AND Zone2_Run, PT := T#4s);
tJamZ3(IN := PE_Zone3 AND Zone3_Run, PT := T#4s);
tJamZ4(IN := PE_Zone4 AND Zone4_Run, PT := T#4s);
tJamP1(IN := PE_Pusher1 AND Sorter_Run, PT := T#4s);
tJamP2(IN := PE_Pusher2 AND Sorter_Run, PT := T#4s);
tJamRej(IN := PE_Reject AND Sorter_Run, PT := T#4s);
tRobotZone(IN := Robot_In_Zone, PT := T#8s);

iNewFault := 0;
IF NOT Guard_Sorter_Closed THEN
    iNewFault := 2;
ELSIF NOT Guard_Robot_Closed THEN
    iNewFault := 3;
ELSIF tP1Ext.Q OR tP1Ret.Q THEN
    iNewFault := 4;
ELSIF tP2Ext.Q OR tP2Ret.Q THEN
    iNewFault := 5;
ELSIF tP1Both.Q OR tP2Both.Q THEN
    iNewFault := 6;
ELSIF tJamA.Q OR tJamB.Q OR tJamZ1.Q OR tJamZ2.Q OR tJamZ3.Q OR tJamZ4.Q
      OR tJamP1.Q OR tJamP2.Q OR tJamRej.Q THEN
    iNewFault := 7;
ELSIF Robot_Fault THEN
    iNewFault := 8;
ELSIF tRobotZone.Q THEN
    iNewFault := 9;
END_IF;

IF NOT EStop_OK THEN
    bFault := TRUE;
    iFault := 1;
ELSIF NOT bFault AND iNewFault <> 0 THEN
    bFault := TRUE;
    iFault := iNewFault;
END_IF;

IF bFault THEN
    iState := 4;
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

(* ================= HMI and stack light ================= *)
Machine_State := iState;
IF bFault THEN
    Fault_Code := iFault;
ELSE
    Fault_Code := 0;
END_IF;
Lamp_Green := (iState = 1) OR (iState = 2) OR (iState = 3);
Lamp_Amber := (iState = 0) OR (iState = 5);
Lamp_Red := (iState = 4);
Lamp_Blue := bLane1Full OR Lane2_Full OR Reject_Full;

END_FUNCTION_BLOCK
```