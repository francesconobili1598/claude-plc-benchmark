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
    FirstScan : BOOL := TRUE;
    St : INT := 0;
    StartPrev : BOOL := TRUE;
    StartEdge : BOOL;
    FaultLatched : BOOL;
    NewFault : INT;
    CauseGone : BOOL;
    Running : BOOL;

    StartT : TON;
    P1ExtT : TON;
    P1RetT : TON;
    P2ExtT : TON;
    P2RetT : TON;
    P1BothT : TON;
    P2BothT : TON;
    JamInA : TON;
    JamInB : TON;
    JamZ1 : TON;
    JamZ2 : TON;
    JamZ3 : TON;
    JamZ4 : TON;
    JamP1 : TON;
    JamP2 : TON;
    JamRej : TON;
    RobotT : TON;
    L1FullT : TON;
    ScanT : TON;
    Z4RerT : TON;

    PickDoneTrig : R_TRIG;
    RejTrig : R_TRIG;
    P1Trig : R_TRIG;
    P1FTrig : F_TRIG;
    P2Trig : R_TRIG;
    P2FTrig : F_TRIG;
    InAF : F_TRIG;
    InBF : F_TRIG;

    Zs : ARRAY[1..4] OF INT;      (* 0 empty, 1 filling, 2 waiting at eye, 3 discharging *)
    ZRun : ARRAY[1..4] OF BOOL;
    PEz : ARRAY[1..4] OF BOOL;
    Z4Known : BOOL;
    Z4Dest : INT;
    Z4SeenEntry : BOOL;

    MergeSrc : INT;
    LastMerged : INT;

    SegA : ARRAY[1..10] OF INT;
    SegB : ARRAY[1..10] OF INT;
    SegC : ARRAY[1..10] OF INT;
    SegACnt : INT;
    SegBCnt : INT;
    SegCCnt : INT;

    P1Phase : INT;                (* 0 idle, 1 extending, 2 retracting *)
    P2Phase : INT;
    P1Wait : BOOL;
    P1Ride : BOOL;
    P1Dest : INT;
    P2Wait : BOOL;
    P2Ride : BOOL;
    P2Dest : INT;

    Lane1Full : BOOL;
    SorterOK : BOOL;
    CanTake : BOOL;
    r : BOOL;
    i : INT;
    n : INT;
    JogA : BOOL;
    JogB : BOOL;
    JogL1 : BOOL;
END_VAR

(* ---------------- power-up ---------------- *)
IF FirstScan THEN
    FirstScan := FALSE;
    IF Mode_Auto THEN
        St := 0;
    ELSE
        St := 5;
    END_IF;
END_IF;

StartEdge := Start_PB AND NOT StartPrev;
StartPrev := Start_PB;

PEz[1] := PE_Zone1;
PEz[2] := PE_Zone2;
PEz[3] := PE_Zone3;
PEz[4] := PE_Zone4;

(* ---------------- counters ---------------- *)
PickDoneTrig(CLK := Robot_Pick_Done);
IF PickDoneTrig.Q THEN
    Count_Lane1 := Count_Lane1 + 1;
END_IF;

RejTrig(CLK := PE_Reject);
IF RejTrig.Q THEN
    Count_Reject := Count_Reject + 1;
    IF SegCCnt > 0 THEN
        FOR i := 1 TO SegCCnt - 1 DO
            SegC[i] := SegC[i + 1];
        END_FOR;
        SegCCnt := SegCCnt - 1;
    END_IF;
END_IF;

(* ---------------- pusher phases from sensors ---------------- *)
IF P1Phase = 1 AND Pusher1_Extended THEN
    P1Phase := 2;
ELSIF P1Phase = 2 AND Pusher1_Retracted AND NOT Pusher1_Extended THEN
    P1Phase := 0;
END_IF;
IF P2Phase = 1 AND Pusher2_Extended THEN
    P2Phase := 2;
    Count_Lane2 := Count_Lane2 + 1;
ELSIF P2Phase = 2 AND Pusher2_Retracted AND NOT Pusher2_Extended THEN
    P2Phase := 0;
END_IF;

(* ---------------- fault timers (previous scan outputs) ---------------- *)
P1ExtT(IN := (P1Phase = 1) AND Pusher1_Extend, PT := T#1S);
P1RetT(IN := (P1Phase = 2) AND NOT Pusher1_Extend AND NOT FaultLatched, PT := T#1S);
P2ExtT(IN := (P2Phase = 1) AND Pusher2_Extend, PT := T#1S);
P2RetT(IN := (P2Phase = 2) AND NOT Pusher2_Extend AND NOT FaultLatched, PT := T#1S);
P1BothT(IN := Pusher1_Retracted AND Pusher1_Extended, PT := T#100MS);
P2BothT(IN := Pusher2_Retracted AND Pusher2_Extended, PT := T#100MS);
JamInA(IN := PE_InfeedA AND InfeedA_Run, PT := T#4S);
JamInB(IN := PE_InfeedB AND InfeedB_Run, PT := T#4S);
JamZ1(IN := PE_Zone1 AND Zone1_Run, PT := T#4S);
JamZ2(IN := PE_Zone2 AND Zone2_Run, PT := T#4S);
JamZ3(IN := PE_Zone3 AND Zone3_Run, PT := T#4S);
JamZ4(IN := PE_Zone4 AND Zone4_Run, PT := T#4S);
JamP1(IN := PE_Pusher1 AND Sorter_Run, PT := T#4S);
JamP2(IN := PE_Pusher2 AND Sorter_Run, PT := T#4S);
JamRej(IN := PE_Reject AND Sorter_Run, PT := T#4S);
RobotT(IN := Robot_In_Zone, PT := T#8S);

NewFault := 0;
IF NOT EStop_OK THEN
    NewFault := 1;
ELSIF NOT Guard_Sorter_Closed THEN
    NewFault := 2;
ELSIF NOT Guard_Robot_Closed THEN
    NewFault := 3;
ELSIF P1ExtT.Q OR P1RetT.Q THEN
    NewFault := 4;
ELSIF P2ExtT.Q OR P2RetT.Q THEN
    NewFault := 5;
ELSIF P1BothT.Q OR P2BothT.Q THEN
    NewFault := 6;
ELSIF JamInA.Q OR JamInB.Q OR JamZ1.Q OR JamZ2.Q OR JamZ3.Q OR JamZ4.Q OR JamP1.Q OR JamP2.Q OR JamRej.Q THEN
    NewFault := 7;
ELSIF Robot_Fault THEN
    NewFault := 8;
ELSIF RobotT.Q THEN
    NewFault := 9;
END_IF;

IF NOT EStop_OK THEN
    FaultLatched := TRUE;
    Fault_Code := 1;
ELSIF NewFault <> 0 AND NOT FaultLatched THEN
    FaultLatched := TRUE;
    Fault_Code := NewFault;
END_IF;

(* ---------------- reset ---------------- *)
CauseGone := EStop_OK AND Guard_Sorter_Closed AND Guard_Robot_Closed
             AND NOT (Pusher1_Retracted AND Pusher1_Extended)
             AND NOT (Pusher2_Retracted AND Pusher2_Extended)
             AND NOT Robot_Fault AND NOT Robot_In_Zone;
IF FaultLatched AND Reset_PB AND CauseGone AND NewFault = 0 THEN
    FaultLatched := FALSE;
    Fault_Code := 0;
    IF Mode_Auto THEN
        St := 0;
    ELSE
        St := 5;
    END_IF;
END_IF;

(* ---------------- state machine ---------------- *)
IF FaultLatched THEN
    St := 4;
ELSE
    CASE St OF
        0:
            IF NOT Mode_Auto THEN
                St := 5;
            ELSIF StartEdge AND Stop_PB AND EStop_OK AND Guard_Sorter_Closed AND Guard_Robot_Closed THEN
                St := 1;
            END_IF;
        1:
            IF NOT Stop_PB THEN
                St := 0;
            ELSIF NOT Mode_Auto THEN
                St := 5;
            ELSIF StartT.Q THEN
                St := 2;
            END_IF;
        2:
            IF (NOT Stop_PB) OR (NOT Mode_Auto) THEN
                St := 3;
            END_IF;
        3:
            IF P1Phase = 0 AND P2Phase = 0 AND Pusher1_Retracted AND Pusher2_Retracted THEN
                IF Mode_Auto THEN
                    St := 0;
                ELSE
                    St := 5;
                END_IF;
            END_IF;
        4:
            IF Mode_Auto THEN
                St := 0;
            ELSE
                St := 5;
            END_IF;
        5:
            IF Mode_Auto THEN
                St := 0;
            END_IF;
    ELSE
        St := 0;
    END_CASE;
END_IF;
StartT(IN := (St = 1), PT := T#3S);

Running := (St = 2);

(* ---------------- jog selection ---------------- *)
JogA := (St = 5) AND Jog_PB AND (Jog_Select = 1);
JogB := (St = 5) AND Jog_PB AND (Jog_Select = 2);
JogL1 := (St = 5) AND Jog_PB AND (Jog_Select = 3) AND NOT Robot_In_Zone;

(* ---------------- lane 1 ---------------- *)
Lane1_Run := (Running AND NOT Robot_In_Zone) OR JogL1;
L1FullT(IN := PE_Lane1_Entry AND Lane1_Run, PT := T#2S);
IF L1FullT.Q THEN
    Lane1Full := TRUE;
END_IF;
IF NOT PE_Lane1_Entry THEN
    Lane1Full := FALSE;
END_IF;

(* ---------------- scanner ---------------- *)
ScanT(IN := PE_Zone4 AND (Zs[4] <> 3) AND NOT Z4Known, PT := T#500MS);
IF Scan_Done AND (Zs[4] <> 3) THEN
    Z4Known := TRUE;
    IF Scan_Code = 1 OR Scan_Code = 2 THEN
        Z4Dest := Scan_Code;
    ELSE
        Z4Dest := 0;
    END_IF;
ELSIF ScanT.Q AND NOT Z4Known THEN
    Z4Known := TRUE;
    Z4Dest := 0;
END_IF;

(* rule 15: reroute a box held at zone 4 for a full lane *)
Z4RerT(IN := Running AND (Zs[4] = 2) AND Z4Known
             AND (((Z4Dest = 1) AND Lane1Full) OR ((Z4Dest = 2) AND Lane2_Full)),
       PT := T#15S);
IF Z4RerT.Q THEN
    Z4Dest := 0;
    Count_Rerouted := Count_Rerouted + 1;
END_IF;

(* ---------------- pusher 1 box handling ---------------- *)
P1Trig(CLK := PE_Pusher1);
P1FTrig(CLK := PE_Pusher1);
IF P1FTrig.Q AND P1Ride THEN
    IF SegBCnt < 10 THEN
        SegBCnt := SegBCnt + 1;
        SegB[SegBCnt] := P1Dest;
    END_IF;
    P1Ride := FALSE;
END_IF;
IF P1Trig.Q AND NOT P1Wait AND NOT P1Ride AND (P1Phase = 0) THEN
    IF SegACnt > 0 THEN
        P1Dest := SegA[1];
        FOR i := 1 TO SegACnt - 1 DO
            SegA[i] := SegA[i + 1];
        END_FOR;
        SegACnt := SegACnt - 1;
    ELSE
        P1Dest := 0;
    END_IF;
    IF P1Dest = 1 THEN
        IF Lane1Full THEN
            P1Dest := 0;
            Count_Rerouted := Count_Rerouted + 1;
            P1Ride := TRUE;
        ELSE
            P1Wait := TRUE;
        END_IF;
    ELSE
        P1Ride := TRUE;
    END_IF;
END_IF;
IF P1Wait THEN
    IF Lane1Full THEN
        P1Wait := FALSE;
        P1Dest := 0;
        P1Ride := TRUE;
        Count_Rerouted := Count_Rerouted + 1;
    ELSIF Running AND (P1Phase = 0) AND Pusher1_Retracted AND NOT PE_Lane1_Entry AND NOT Robot_In_Zone THEN
        P1Wait := FALSE;
        P1Phase := 1;
    END_IF;
END_IF;

(* ---------------- pusher 2 box handling ---------------- *)
P2Trig(CLK := PE_Pusher2);
P2FTrig(CLK := PE_Pusher2);
IF P2FTrig.Q AND P2Ride THEN
    IF SegCCnt < 10 THEN
        SegCCnt := SegCCnt + 1;
        SegC[SegCCnt] := P2Dest;
    END_IF;
    P2Ride := FALSE;
END_IF;
IF P2Trig.Q AND NOT P2Wait AND NOT P2Ride AND (P2Phase = 0) THEN
    IF SegBCnt > 0 THEN
        P2Dest := SegB[1];
        FOR i := 1 TO SegBCnt - 1 DO
            SegB[i] := SegB[i + 1];
        END_FOR;
        SegBCnt := SegBCnt - 1;
    ELSE
        P2Dest := 0;
    END_IF;
    IF P2Dest = 2 THEN
        IF Lane2_Full THEN
            P2Dest := 0;
            Count_Rerouted := Count_Rerouted + 1;
            P2Ride := TRUE;
        ELSE
            P2Wait := TRUE;
        END_IF;
    ELSE
        P2Ride := TRUE;
    END_IF;
END_IF;
IF P2Wait THEN
    IF Lane2_Full THEN
        P2Wait := FALSE;
        P2Dest := 0;
        P2Ride := TRUE;
        Count_Rerouted := Count_Rerouted + 1;
    ELSIF Running AND (P2Phase = 0) AND Pusher2_Retracted THEN
        P2Wait := FALSE;
        P2Phase := 1;
    END_IF;
END_IF;

(* ---------------- sorter ---------------- *)
SorterOK := Running AND (P1Phase = 0) AND (P2Phase = 0)
            AND Pusher1_Retracted AND Pusher2_Retracted
            AND NOT P1Wait AND NOT P2Wait;

(* ---------------- zone 4 tracking ---------------- *)
IF Zs[4] = 3 THEN
    IF PE_Sorter_Entry THEN
        Z4SeenEntry := TRUE;
    ELSIF Z4SeenEntry THEN
        Zs[4] := 0;
        Z4SeenEntry := FALSE;
    END_IF;
END_IF;
IF ((Zs[4] = 0) OR (Zs[4] = 1)) AND PE_Zone4 THEN
    Zs[4] := 2;
END_IF;
IF (Zs[4] = 2) AND Running AND Z4Known AND SorterOK THEN
    CanTake := ((Z4Dest = 1) AND NOT Lane1Full)
               OR ((Z4Dest = 2) AND NOT Lane2_Full)
               OR ((Z4Dest = 0) AND NOT Reject_Full);
    IF CanTake THEN
        IF SegACnt < 10 THEN
            SegACnt := SegACnt + 1;
            SegA[SegACnt] := Z4Dest;
        END_IF;
        Zs[4] := 3;
        Z4Known := FALSE;
        Z4SeenEntry := FALSE;
    END_IF;
END_IF;

(* ---------------- zones 3 .. 1 ---------------- *)
FOR n := 3 TO 1 BY -1 DO
    IF (Zs[n] = 3) AND NOT PEz[n] THEN
        Zs[n] := 0;
    END_IF;
    IF ((Zs[n] = 0) OR (Zs[n] = 1)) AND PEz[n] THEN
        Zs[n] := 2;
    END_IF;
    IF (Zs[n] = 2) AND Running AND (Zs[n + 1] = 0) THEN
        Zs[n] := 3;
        Zs[n + 1] := 1;
        IF n = 3 THEN
            Z4Known := FALSE;
        END_IF;
    END_IF;
END_FOR;

(* ---------------- merge ---------------- *)
InAF(CLK := PE_InfeedA);
InBF(CLK := PE_InfeedB);
IF (St = 5) AND InAF.Q AND (MergeSrc <> 1) AND (Zs[1] = 0) THEN
    Zs[1] := 1;
END_IF;
IF (St = 5) AND InBF.Q AND (MergeSrc <> 2) AND (Zs[1] = 0) THEN
    Zs[1] := 1;
END_IF;
IF (MergeSrc = 1) AND NOT PE_InfeedA THEN
    MergeSrc := 0;
END_IF;
IF (MergeSrc = 2) AND NOT PE_InfeedB THEN
    MergeSrc := 0;
END_IF;
IF Running AND (MergeSrc = 0) AND (Zs[1] = 0) THEN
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
        LastMerged := MergeSrc;
        Zs[1] := 1;
    END_IF;
END_IF;

(* ---------------- conveyor outputs ---------------- *)
FOR n := 1 TO 3 DO
    ZRun[n] := Running AND ((Zs[n] = 1) OR (Zs[n] = 3));
END_FOR;
ZRun[4] := Running AND ((Zs[4] = 1) OR ((Zs[4] = 3) AND SorterOK));

FOR n := 3 TO 1 BY -1 DO
    IF Zs[n] = 3 THEN
        r := ZRun[n] AND ZRun[n + 1];
        ZRun[n] := r;
        ZRun[n + 1] := r;
    END_IF;
END_FOR;

InfeedA_Run := Running AND ((MergeSrc = 1) OR NOT PE_InfeedA);
InfeedB_Run := Running AND ((MergeSrc = 2) OR NOT PE_InfeedB);
IF MergeSrc = 1 THEN
    r := InfeedA_Run AND ZRun[1];
    InfeedA_Run := r;
    ZRun[1] := r;
ELSIF MergeSrc = 2 THEN
    r := InfeedB_Run AND ZRun[1];
    InfeedB_Run := r;
    ZRun[1] := r;
END_IF;
IF JogA THEN
    InfeedA_Run := TRUE;
END_IF;
IF JogB THEN
    InfeedB_Run := TRUE;
END_IF;

Zone1_Run := ZRun[1];
Zone2_Run := ZRun[2];
Zone3_Run := ZRun[3];
Zone4_Run := ZRun[4];
Sorter_Run := SorterOK;

Pusher1_Extend := (NOT FaultLatched) AND ((St = 2) OR (St = 3)) AND (P1Phase = 1);
Pusher2_Extend := (NOT FaultLatched) AND ((St = 2) OR (St = 3)) AND (P2Phase = 1);

Box_Ready := Running AND Robot_Ready AND PE_Pick AND NOT Robot_Pick_Done;
Horn := (St = 1);

Lamp_Green := (St = 1) OR (St = 2) OR (St = 3);
Lamp_Amber := (St = 0) OR (St = 5);
Lamp_Red := (St = 4);
Lamp_Blue := Lane1Full OR Lane2_Full OR Reject_Full;

Machine_State := St;
IF NOT FaultLatched THEN
    Fault_Code := 0;
END_IF;

END_FUNCTION_BLOCK
```