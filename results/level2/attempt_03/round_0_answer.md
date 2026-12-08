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
    Init : BOOL := FALSE;

    (* edge memories *)
    StartPrev : BOOL;
    PickPrev : BOOL;
    RejPrev : BOOL;
    P1Prev : BOOL;
    P2Prev : BOOL;
    Z4Prev : BOOL;
    StartEdge : BOOL;
    PickEdge : BOOL;
    RejEdge : BOOL;
    P1Rise : BOOL;
    P2Rise : BOOL;
    Z4Rise : BOOL;

    (* tracking *)
    PEZ : ARRAY[1..4] OF BOOL;
    Occ : ARRAY[1..4] OF BOOL;      (* zone holds a box or one is on its way in *)
    Xfer : ARRAY[1..3] OF BOOL;     (* box in zone n moving to zone n+1 *)
    ZRun : ARRAY[1..4] OF BOOL;
    Merging : INT := 0;             (* 0 none, 1 infeed A, 2 infeed B *)
    LastMerge : INT := 2;
    Sel : INT;
    Dest4 : INT := 0;               (* 0 unknown, 1 lane 1, 2 lane 2, 3 reject *)
    Releasing : BOOL;
    SeenEntry : BOOL;
    CanTake : BOOL;
    Q0 : ARRAY[0..9] OF INT;        (* boxes on sorter before pusher 1 *)
    Q0N : INT := 0;
    Q1 : ARRAY[0..9] OF INT;        (* boxes between pusher 1 and pusher 2 *)
    Q1N : INT := 0;
    Q2N : INT := 0;                 (* boxes after pusher 2 (to reject) *)
    P1State : INT := 0;             (* 0 idle, 1 box waiting, 2 extending, 3 retracting *)
    P2State : INT := 0;
    Lane1Full : BOOL;
    Running : BOOL;
    SorterOK : BOOL;
    i : INT;
    k : INT;
    d : INT;
    NewCode : INT;
    JamAny : BOOL;

    (* previous-scan outputs *)
    PrevInfA : BOOL;
    PrevInfB : BOOL;
    PrevZ1 : BOOL;
    PrevZ2 : BOOL;
    PrevZ3 : BOOL;
    PrevZ4 : BOOL;
    PrevSorter : BOOL;
    PrevLane1 : BOOL;
    PrevP1Ext : BOOL;
    PrevP2Ext : BOOL;

    (* timers *)
    TmrStart : TON;
    TmrP1Ext : TON;
    TmrP1Ret : TON;
    TmrP2Ext : TON;
    TmrP2Ret : TON;
    TmrSens : TON;
    TmrRobot : TON;
    TmrJamInfA : TON;
    TmrJamInfB : TON;
    TmrJamZ1 : TON;
    TmrJamZ2 : TON;
    TmrJamZ3 : TON;
    TmrJamZ4 : TON;
    TmrJamP1 : TON;
    TmrJamP2 : TON;
    TmrJamRej : TON;
    TmrScan : TON;
    TmrL1Full : TON;
    TmrReroute : TON;
END_VAR

PEZ[1] := PE_Zone1;
PEZ[2] := PE_Zone2;
PEZ[3] := PE_Zone3;
PEZ[4] := PE_Zone4;

(* ---------------- first scan ---------------- *)
IF NOT Init THEN
    Init := TRUE;
    StartPrev := Start_PB;
    PickPrev := Robot_Pick_Done;
    RejPrev := PE_Reject;
    P1Prev := PE_Pusher1;
    P2Prev := PE_Pusher2;
    Z4Prev := FALSE;
    Machine_State := 0;
    Fault_Code := 0;
    LastMerge := 2;
END_IF;

(* ---------------- edges ---------------- *)
StartEdge := Start_PB AND NOT StartPrev;     StartPrev := Start_PB;
PickEdge := Robot_Pick_Done AND NOT PickPrev; PickPrev := Robot_Pick_Done;
RejEdge := PE_Reject AND NOT RejPrev;         RejPrev := PE_Reject;
P1Rise := PE_Pusher1 AND NOT P1Prev;          P1Prev := PE_Pusher1;
P2Rise := PE_Pusher2 AND NOT P2Prev;          P2Prev := PE_Pusher2;
Z4Rise := PE_Zone4 AND NOT Z4Prev;            Z4Prev := PE_Zone4;

IF PickEdge THEN
    Count_Lane1 := Count_Lane1 + 1;
END_IF;

(* ---------------- fault timers ---------------- *)
TmrP1Ext(IN := PrevP1Ext AND NOT Pusher1_Extended, PT := T#1s);
TmrP1Ret(IN := (P1State = 3) AND NOT Pusher1_Retracted AND (Fault_Code = 0), PT := T#1s);
TmrP2Ext(IN := PrevP2Ext AND NOT Pusher2_Extended, PT := T#1s);
TmrP2Ret(IN := (P2State = 3) AND NOT Pusher2_Retracted AND (Fault_Code = 0), PT := T#1s);
TmrSens(IN := (Pusher1_Retracted AND Pusher1_Extended) OR (Pusher2_Retracted AND Pusher2_Extended), PT := T#100ms);
TmrRobot(IN := Robot_In_Zone, PT := T#8s);
TmrJamInfA(IN := PE_InfeedA AND PrevInfA, PT := T#4s);
TmrJamInfB(IN := PE_InfeedB AND PrevInfB, PT := T#4s);
TmrJamZ1(IN := PE_Zone1 AND PrevZ1, PT := T#4s);
TmrJamZ2(IN := PE_Zone2 AND PrevZ2, PT := T#4s);
TmrJamZ3(IN := PE_Zone3 AND PrevZ3, PT := T#4s);
TmrJamZ4(IN := PE_Zone4 AND PrevZ4, PT := T#4s);
TmrJamP1(IN := PE_Pusher1 AND PrevSorter, PT := T#4s);
TmrJamP2(IN := PE_Pusher2 AND PrevSorter, PT := T#4s);
TmrJamRej(IN := PE_Reject AND PrevSorter, PT := T#4s);

JamAny := TmrJamInfA.Q OR TmrJamInfB.Q OR TmrJamZ1.Q OR TmrJamZ2.Q OR TmrJamZ3.Q
          OR TmrJamZ4.Q OR TmrJamP1.Q OR TmrJamP2.Q OR TmrJamRej.Q;

(* ---------------- reset ---------------- *)
IF (Fault_Code <> 0) AND Reset_PB AND EStop_OK AND Guard_Sorter_Closed AND Guard_Robot_Closed
   AND NOT (Pusher1_Retracted AND Pusher1_Extended)
   AND NOT (Pusher2_Retracted AND Pusher2_Extended)
   AND NOT Robot_Fault AND NOT Robot_In_Zone THEN
    Fault_Code := 0;
    IF Mode_Auto THEN
        Machine_State := 0;
    ELSE
        Machine_State := 5;
    END_IF;
END_IF;

(* ---------------- fault detection ---------------- *)
NewCode := 0;
IF NOT EStop_OK THEN
    NewCode := 1;
ELSIF NOT Guard_Sorter_Closed THEN
    NewCode := 2;
ELSIF NOT Guard_Robot_Closed THEN
    NewCode := 3;
ELSIF TmrP1Ext.Q OR TmrP1Ret.Q THEN
    NewCode := 4;
ELSIF TmrP2Ext.Q OR TmrP2Ret.Q THEN
    NewCode := 5;
ELSIF TmrSens.Q THEN
    NewCode := 6;
ELSIF JamAny THEN
    NewCode := 7;
ELSIF Robot_Fault THEN
    NewCode := 8;
ELSIF TmrRobot.Q THEN
    NewCode := 9;
END_IF;

IF NewCode <> 0 THEN
    IF (Fault_Code = 0) OR (NewCode = 1) THEN
        Fault_Code := NewCode;
    END_IF;
END_IF;
IF Fault_Code <> 0 THEN
    Machine_State := 4;
END_IF;

(* ---------------- state machine ---------------- *)
CASE Machine_State OF
    0: (* STOPPED *)
        IF NOT Mode_Auto THEN
            Machine_State := 5;
        ELSIF StartEdge AND Stop_PB AND EStop_OK AND Guard_Sorter_Closed
              AND Guard_Robot_Closed AND (Fault_Code = 0) THEN
            Machine_State := 1;
        END_IF;
    1: (* STARTING *)
        IF NOT Mode_Auto THEN
            Machine_State := 5;
        ELSIF NOT Stop_PB THEN
            Machine_State := 0;
        END_IF;
    2: (* RUNNING *)
        IF (NOT Mode_Auto) OR (NOT Stop_PB) THEN
            Machine_State := 3;
        END_IF;
    3: (* STOPPING *)
        IF ((P1State = 0) OR (P1State = 1)) AND ((P2State = 0) OR (P2State = 1))
           AND Pusher1_Retracted AND Pusher2_Retracted THEN
            IF Mode_Auto THEN
                Machine_State := 0;
            ELSE
                Machine_State := 5;
            END_IF;
        END_IF;
    4: (* FAULTED: left only by reset *)
        ;
    5: (* MANUAL *)
        IF Mode_Auto THEN
            Machine_State := 0;
        END_IF;
ELSE
    Machine_State := 0;
END_CASE;

TmrStart(IN := (Machine_State = 1), PT := T#3s);
IF (Machine_State = 1) AND TmrStart.Q THEN
    Machine_State := 2;
END_IF;

Running := (Machine_State = 2) AND (Fault_Code = 0);

(* ---------------- scanner (any state) ---------------- *)
IF Z4Rise AND NOT Releasing THEN
    Dest4 := 0;
END_IF;
IF Scan_Done AND NOT Releasing THEN
    IF Scan_Code = 1 THEN
        Dest4 := 1;
    ELSIF Scan_Code = 2 THEN
        Dest4 := 2;
    ELSE
        Dest4 := 3;
    END_IF;
END_IF;
TmrScan(IN := PE_Zone4 AND NOT Releasing, PT := T#500ms);
IF TmrScan.Q AND (Dest4 = 0) THEN
    Dest4 := 3;
END_IF;

(* ---------------- lane 1 full ---------------- *)
TmrL1Full(IN := PE_Lane1_Entry AND PrevLane1, PT := T#2s);
IF TmrL1Full.Q THEN
    Lane1Full := TRUE;
ELSIF NOT PE_Lane1_Entry THEN
    Lane1Full := FALSE;
END_IF;

(* ---------------- sorter events ---------------- *)
IF RejEdge THEN
    Count_Reject := Count_Reject + 1;
    IF Q2N > 0 THEN
        Q2N := Q2N - 1;
    END_IF;
END_IF;

IF P2Rise THEN
    IF Q1N > 0 THEN
        d := Q1[0];
        FOR k := 0 TO 8 DO
            Q1[k] := Q1[k + 1];
        END_FOR;
        Q1N := Q1N - 1;
    ELSE
        d := 3;
    END_IF;
    IF d = 2 THEN
        IF Lane2_Full THEN
            Count_Rerouted := Count_Rerouted + 1;
            Q2N := Q2N + 1;
        ELSE
            P2State := 1;
        END_IF;
    ELSE
        Q2N := Q2N + 1;
    END_IF;
END_IF;

IF P1Rise THEN
    IF Q0N > 0 THEN
        d := Q0[0];
        FOR k := 0 TO 8 DO
            Q0[k] := Q0[k + 1];
        END_FOR;
        Q0N := Q0N - 1;
    ELSE
        d := 3;
    END_IF;
    IF d = 1 THEN
        IF Lane1Full THEN
            Count_Rerouted := Count_Rerouted + 1;
            IF Q1N < 10 THEN
                Q1[Q1N] := 3;
                Q1N := Q1N + 1;
            END_IF;
        ELSE
            P1State := 1;
        END_IF;
    ELSE
        IF Q1N < 10 THEN
            Q1[Q1N] := d;
            Q1N := Q1N + 1;
        END_IF;
    END_IF;
END_IF;

(* ---------------- pusher 1 ---------------- *)
IF P1State = 1 THEN
    IF Lane1Full THEN
        Count_Rerouted := Count_Rerouted + 1;
        IF Q1N < 10 THEN
            Q1[Q1N] := 3;
            Q1N := Q1N + 1;
        END_IF;
        P1State := 0;
    ELSIF Running AND NOT PE_Lane1_Entry AND NOT Robot_In_Zone AND Pusher1_Retracted THEN
        P1State := 2;
    END_IF;
ELSIF P1State = 2 THEN
    IF Pusher1_Extended THEN
        P1State := 3;
    END_IF;
ELSIF P1State = 3 THEN
    IF Pusher1_Retracted AND NOT Pusher1_Extended THEN
        P1State := 0;
    END_IF;
END_IF;

(* ---------------- pusher 2 ---------------- *)
IF P2State = 1 THEN
    IF Lane2_Full THEN
        Count_Rerouted := Count_Rerouted + 1;
        Q2N := Q2N + 1;
        P2State := 0;
    ELSIF Running AND Pusher2_Retracted THEN
        P2State := 2;
    END_IF;
ELSIF P2State = 2 THEN
    IF Pusher2_Extended THEN
        P2State := 3;
        Count_Lane2 := Count_Lane2 + 1;
    END_IF;
ELSIF P2State = 3 THEN
    IF Pusher2_Retracted AND NOT Pusher2_Extended THEN
        P2State := 0;
    END_IF;
END_IF;

SorterOK := Running AND (P1State = 0) AND (P2State = 0)
            AND Pusher1_Retracted AND Pusher2_Retracted;

(* ---------------- zone tracking: completions ---------------- *)
IF (Merging = 1) AND NOT PE_InfeedA THEN
    Merging := 0;
    LastMerge := 1;
ELSIF (Merging = 2) AND NOT PE_InfeedB THEN
    Merging := 0;
    LastMerge := 2;
END_IF;

FOR i := 1 TO 3 DO
    IF Xfer[i] AND NOT PEZ[i] THEN
        Xfer[i] := FALSE;
        Occ[i] := FALSE;
    END_IF;
END_FOR;

IF Releasing THEN
    IF PE_Sorter_Entry THEN
        SeenEntry := TRUE;
    ELSIF SeenEntry THEN
        Releasing := FALSE;
        SeenEntry := FALSE;
        Occ[4] := FALSE;
        Dest4 := 0;
    END_IF;
END_IF;

(* adopt untracked boxes seen at a zone eye *)
FOR i := 1 TO 4 DO
    IF PEZ[i] AND NOT Occ[i] THEN
        Occ[i] := TRUE;
    END_IF;
END_FOR;

(* ---------------- reroute at zone 4 after 15 s ---------------- *)
TmrReroute(IN := Running AND Occ[4] AND PE_Zone4 AND NOT Releasing
                 AND (((Dest4 = 1) AND Lane1Full) OR ((Dest4 = 2) AND Lane2_Full)),
           PT := T#15s);
IF TmrReroute.Q THEN
    Dest4 := 3;
    Count_Rerouted := Count_Rerouted + 1;
END_IF;

(* ---------------- release onto sorter ---------------- *)
CanTake := ((Dest4 = 1) AND NOT Lane1Full)
        OR ((Dest4 = 2) AND NOT Lane2_Full)
        OR ((Dest4 = 3) AND NOT Reject_Full);
IF Running AND Occ[4] AND PE_Zone4 AND NOT Releasing AND NOT Xfer[3]
   AND (Dest4 <> 0) AND SorterOK AND CanTake THEN
    Releasing := TRUE;
    SeenEntry := FALSE;
    IF Q0N < 10 THEN
        Q0[Q0N] := Dest4;
        Q0N := Q0N + 1;
    END_IF;
END_IF;

(* ---------------- zone transfers ---------------- *)
IF Running THEN
    FOR i := 3 TO 1 BY -1 DO
        IF Occ[i] AND PEZ[i] AND NOT Xfer[i] AND NOT Occ[i + 1] THEN
            Xfer[i] := TRUE;
            Occ[i + 1] := TRUE;
        END_IF;
    END_FOR;

    IF (Merging = 0) AND NOT Occ[1] THEN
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
            Merging := Sel;
            Occ[1] := TRUE;
        END_IF;
    END_IF;
END_IF;

(* ---------------- outputs ---------------- *)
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
    InfeedA_Run := (Merging = 1) OR NOT PE_InfeedA;
    InfeedB_Run := (Merging = 2) OR NOT PE_InfeedB;
    ZRun[1] := (Merging <> 0) OR Xfer[1] OR (Occ[1] AND NOT PEZ[1]);
    ZRun[2] := Xfer[1] OR Xfer[2] OR (Occ[2] AND NOT PEZ[2]);
    ZRun[3] := Xfer[2] OR Xfer[3] OR (Occ[3] AND NOT PEZ[3]);
    ZRun[4] := Xfer[3] OR (Occ[4] AND NOT PEZ[4] AND NOT Releasing) OR (Releasing AND SorterOK);
    Sorter_Run := SorterOK;
    Lane1_Run := NOT Robot_In_Zone;
    Box_Ready := Robot_Ready AND PE_Pick AND NOT Robot_Pick_Done;
ELSIF (Machine_State = 5) AND (Fault_Code = 0) AND Jog_PB THEN
    IF Jog_Select = 1 THEN
        InfeedA_Run := TRUE;
    ELSIF Jog_Select = 2 THEN
        InfeedB_Run := TRUE;
    ELSIF Jog_Select = 3 THEN
        Lane1_Run := NOT Robot_In_Zone;
    END_IF;
END_IF;

Zone1_Run := ZRun[1];
Zone2_Run := ZRun[2];
Zone3_Run := ZRun[3];
Zone4_Run := ZRun[4];

Pusher1_Extend := (P1State = 2) AND ((Machine_State = 2) OR (Machine_State = 3)) AND (Fault_Code = 0);
Pusher2_Extend := (P2State = 2) AND ((Machine_State = 2) OR (Machine_State = 3)) AND (Fault_Code = 0);

Horn := (Machine_State = 1) AND (Fault_Code = 0);

Lamp_Green := (Machine_State = 1) OR (Machine_State = 2) OR (Machine_State = 3);
Lamp_Amber := (Machine_State = 0) OR (Machine_State = 5);
Lamp_Red := (Machine_State = 4);
Lamp_Blue := Lane1Full OR Lane2_Full OR Reject_Full;

(* ---------------- final fault override ---------------- *)
IF Fault_Code <> 0 THEN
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
    Machine_State := 4;
    Lamp_Green := FALSE;
    Lamp_Amber := FALSE;
    Lamp_Red := TRUE;
END_IF;

(* ---------------- remember outputs ---------------- *)
PrevInfA := InfeedA_Run;
PrevInfB := InfeedB_Run;
PrevZ1 := Zone1_Run;
PrevZ2 := Zone2_Run;
PrevZ3 := Zone3_Run;
PrevZ4 := Zone4_Run;
PrevSorter := Sorter_Run;
PrevLane1 := Lane1_Run;
PrevP1Ext := Pusher1_Extend;
PrevP2Ext := Pusher2_Extend;

END_FUNCTION_BLOCK
```