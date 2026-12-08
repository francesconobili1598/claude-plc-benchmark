# Engineering change request ECR-0417: checkweigher on Zone 3

Line 4, packaging cell PC-2. Program: function block `CellControl`, rev 2.6, attached below. It runs in production today.

You are the controls engineer. There is no functional specification for this cell: the program is the documentation. Make the change below in the program and hand back the complete modified program.

Platform: the function block is called once every 10 ms scan with fresh inputs, and its outputs go straight to the machine. The compiler is STruC++ (IEC 61131-3 Structured Text); the standard IEC function blocks (TON, TOF, R_TRIG, ...) and the OSCAT BASIC library are available, so do not give your own blocks or types the same names.

## Why

Customer complaints about underfilled boxes. Quality has had a checkweigher installed in the cell.

## What changed on the machine

- Zone 3's belt now runs over a weighing platform. The checkweigher weighs the box that stands at `PE_Zone3`: once a box has stood still at `PE_Zone3` (Zone 3 stopped) for 0.5 s, the checkweigher sets `Weigh_Done` TRUE for exactly one scan, together with `Weight_OK`: TRUE = weight within tolerance, FALSE = underweight. `Weight_OK` is only meaningful in that scan. A box that moves on before it has stood still for 0.5 s is not weighed.
- The checkweigher works in every machine state, like the scanner.
- Nothing else on the machine has changed.

## Required changes

1. **Interface**: add the inputs `Weigh_Done : BOOL` and `Weight_OK : BOOL`, and the output `Count_Underweight : INT`. Keep every existing input and output exactly as it is.
2. **Every box is weighed**: a box that reaches `PE_Zone3` waits there, with Zone 3 stopped, until its weight result has arrived. Only then may it move on to Zone 4, under the existing rules.
3. **Underweight boxes go to the reject bin**, whatever their barcode says. They wait at Zone 4 for the reject bin like a box with no read. They are not rerouted boxes (`Count_Rerouted` does not count them) and they count in `Count_Reject` like every box that drops into the bin.
4. **Count_Underweight**: add 1 for every underweight result. It starts at 0 at power-up and only counts up.
5. **New fault 10, checkweigher**: in RUNNING, a box has stood at `PE_Zone3` with Zone 3 stopped for 2 s without a weight result. It is handled like every other fault: latched, everything off in the same scan, same priority rules, same Reset conditions.
6. **Keep every weight result with its box**: capture every result, in every machine state, and keep it with the box it belongs to until that box has left the cell, through stops, faults and resets.
7. **Change nothing else.** All existing behaviour must stay exactly as it is: the cell's existing acceptance tests will be run again on your program, together with new tests for this change.

## The current program (rev 2.6)

```iecst
(* ==========================================================================================
   LINE 4 - PACKAGING CELL PC-2 - FB CellControl
   ------------------------------------------------------------------------------------------
   Rev   Date        By    Change
   1.0   2011-03-14  GBA   first commissioning, single infeed, 4 accumulation zones, 1 pusher
   1.3   2013-09-02  GBA   infeed B added, merge logic (alternating)
   1.4   2013-10-21  GBA   jam monitoring on all zone eyes
   2.0   2016-05-20  MKR   lane 1 to palletising robot (was manual packing table), pusher 2 + chute
   2.1   2016-06-08  MKR   robot timeout 8s (was 5s), robot guard
   2.2   2017-01-30  MKR   reject bin full -> hold at zone 4
   2.4   2019-11-27  STZ   sorter entry eye, zone 4 empty only after entry eye, lane full rerouting
   2.5   2021-02-15  STZ   manual jog for lane 1, key switch
   2.6   2023-04-03  STZ   horn 3s before start (safety audit)
   ------------------------------------------------------------------------------------------
   NOTE: do not change zone timing without asking GBA (merge collisions in 2013!)
   R_Step: 0=stop 1=horn 2=auto 3=stopping 4=fault
   Fault codes: 1 estop 2 guard sorter 3 guard robot 4 pusher1 5 pusher2 6 pusher sensors
                7 jam 8 robot fault 9 robot timeout
   ========================================================================================== *)

FUNCTION_BLOCK CellControl
VAR_INPUT
    Start_PB : BOOL;
    Stop_PB : BOOL;             (* NC *)
    Reset_PB : BOOL;
    EStop_OK : BOOL;
    Guard_Sorter_Closed : BOOL;
    Guard_Robot_Closed : BOOL;
    Mode_Auto : BOOL;
    Jog_PB : BOOL;
    Jog_Select : INT;
    PE_InfeedA : BOOL;
    PE_InfeedB : BOOL;
    PE_Zone1 : BOOL;
    PE_Zone2 : BOOL;
    PE_Zone3 : BOOL;
    PE_Zone4 : BOOL;
    PE_Sorter_Entry : BOOL;
    Scan_Done : BOOL;
    Scan_Code : INT;
    PE_Pusher1 : BOOL;
    PE_Pusher2 : BOOL;
    PE_Reject : BOOL;
    Pusher1_Retracted : BOOL;
    Pusher1_Extended : BOOL;
    Pusher2_Retracted : BOOL;
    Pusher2_Extended : BOOL;
    PE_Lane1_Entry : BOOL;
    PE_Pick : BOOL;
    Lane2_Full : BOOL;
    Reject_Full : BOOL;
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
    Pusher1_Extend : BOOL;
    Pusher2_Extend : BOOL;
    Lane1_Run : BOOL;
    Box_Ready : BOOL;
    Horn : BOOL;
    Lamp_Green : BOOL;
    Lamp_Amber : BOOL;
    Lamp_Red : BOOL;
    Lamp_Blue : BOOL;
    Machine_State : INT;
    Fault_Code : INT;
    Count_Lane1 : INT;
    Count_Lane2 : INT;
    Count_Reject : INT;
    Count_Rerouted : INT;
END_VAR
VAR
    M_Init : BOOL;
    R_Step : INT;
    M_Auto_Run : BOOL;
    M_Start_Old : BOOL;
    M_Reset_Old : BOOL;
    M_PE_A_Old : BOOL;
    M_PE_B_Old : BOOL;
    M_Z1_Old : BOOL;
    M_Z2_Old : BOOL;
    M_Z3_Old : BOOL;
    M_Z4_Old : BOOL;
    M_Ent_Old : BOOL;
    M_L1_Run_Old : BOOL;
    M_P1_Old : BOOL;
    M_P2_Old : BOOL;
    M_Rej_Old : BOOL;
    M_RbDone_Old : BOOL;
    T_Horn : TON;
    (* merge *)
    R_Merge : INT;               (* 0 = none, 1 = A, 2 = B *)
    R_MergeLast : INT := 2;
    (* zones: Occ = box in zone or coming in, Rel = zone hands its box on *)
    M_Z1_Occ : BOOL;
    M_Z2_Occ : BOOL;
    M_Z3_Occ : BOOL;
    M_Z4_Occ : BOOL;
    M_Z1_Rel : BOOL;
    M_Z2_Rel : BOOL;
    M_Z3_Rel : BOOL;
    M_Z4_Rel : BOOL;
    M_Z4_Out : BOOL;             (* box left zone 4 eye, not yet past entry eye *)
    M_Z1_Mot : BOOL;
    M_Z2_Mot : BOOL;
    M_Z3_Mot : BOOL;
    M_Z4_Mot : BOOL;
    (* scanner *)
    M_Scan_OK : BOOL;
    R_Dest_Z4 : INT;             (* 0 reject, 1 lane 1, 2 lane 2, 3 reject (rerouted) *)
    T_NoRead : TON;
    T_Hold : TON;
    M_Full_Z4 : BOOL;
    M_Avail : BOOL;
    (* sorter queues: Q1 zone4 -> pusher1, Q2 pusher1 -> pusher2, Q3 pusher2 -> end *)
    R_Q1 : ARRAY[0..7] OF INT;
    R_Q1_Head : INT;
    R_Q1_Cnt : INT;
    R_Q2 : ARRAY[0..7] OF INT;
    R_Q2_Head : INT;
    R_Q2_Cnt : INT;
    R_Q3 : ARRAY[0..7] OF INT;
    R_Q3_Head : INT;
    R_Q3_Cnt : INT;
    R_Tmp : INT;
    M_P1_Req : BOOL;
    M_P2_Req : BOOL;
    R_P1_Step : INT;             (* 0 idle 1 out 2 back *)
    R_P2_Step : INT;
    M_Push_Enable : BOOL;
    T_L1_Full : TON;
    M_L1_Full : BOOL;
    T_P1_Out : TON;
    T_P1_In : TON;
    T_P2_Out : TON;
    T_P2_In : TON;
    T_Sens : TON;
    T_Robot : TON;
    T_Jam_A : TON;
    T_Jam_B : TON;
    T_Jam_Z1 : TON;
    T_Jam_Z2 : TON;
    T_Jam_Z3 : TON;
    T_Jam_Z4 : TON;
    T_Jam_P1 : TON;
    T_Jam_P2 : TON;
    T_Jam_Rej : TON;
    M_Spare_07 : BOOL;           (* was: lane 1 manual table full, removed rev 2.0 *)
    R_OldMergeCnt : INT;         (* rev 1.0, not used *)
    (* diagnostics / HMI *)
    R_AlarmLog : ARRAY[0..7] OF INT;
    R_AlarmIdx : INT;
    R_AlarmCnt : DINT;
    R_LastFault : INT;
    R_HMI_Status : DINT;
    T_Tick : TON;
    R_Z1_Run_ds : DINT;
    R_Z2_Run_ds : DINT;
    R_Z3_Run_ds : DINT;
    R_Z4_Run_ds : DINT;
    R_Sort_Run_ds : DINT;
    R_Z1_Busy_ds : DINT;
    R_Z2_Busy_ds : DINT;
    R_Z3_Busy_ds : DINT;
    R_Z4_Busy_ds : DINT;
    R_P1_Cycles : DINT;
    R_P2_Cycles : DINT;
    M_P1_Ext_Old : BOOL;
    M_P2_Ext_Old : BOOL;
    R_Merged_A : DINT;
    R_Merged_B : DINT;
    R_Boxes_In : DINT;
    R_Boxes_Out : DINT;
    R_InCell : DINT;
END_VAR

(* ============================== FIRST SCAN ============================== *)
IF NOT M_Init THEN
    M_Init := TRUE;
    M_Start_Old := TRUE;        (* start held at power on is not a start *)
    M_Reset_Old := TRUE;
    M_PE_A_Old := PE_InfeedA;
    M_PE_B_Old := PE_InfeedB;
    M_Z1_Old := PE_Zone1;
    M_Z2_Old := PE_Zone2;
    M_Z3_Old := PE_Zone3;
    M_Z4_Old := PE_Zone4;
    M_P1_Old := PE_Pusher1;
    M_P2_Old := PE_Pusher2;
    M_Rej_Old := PE_Reject;
    M_RbDone_Old := Robot_Pick_Done;
    M_Ent_Old := PE_Sorter_Entry;
    IF Mode_Auto THEN
        R_Step := 0;
    ELSE
        R_Step := 5;
    END_IF;
END_IF;

(* ============================== FAULTS (1) ============================== *)
IF NOT EStop_OK THEN
    Fault_Code := 1;
ELSIF Fault_Code = 0 THEN
    IF NOT Guard_Sorter_Closed THEN
        Fault_Code := 2;
    ELSIF NOT Guard_Robot_Closed THEN
        Fault_Code := 3;
    ELSIF Robot_Fault THEN
        Fault_Code := 8;
    END_IF;
END_IF;
T_Sens(IN := (Pusher1_Extended AND Pusher1_Retracted) OR (Pusher2_Extended AND Pusher2_Retracted), PT := T#100ms);
T_Robot(IN := Robot_In_Zone, PT := T#8s);     (* rev 2.1: 8s *)
IF Fault_Code = 0 THEN
    IF T_Sens.Q THEN
        Fault_Code := 6;
    ELSIF T_Robot.Q THEN
        Fault_Code := 9;
    END_IF;
END_IF;

(* reset *)
IF Reset_PB AND NOT M_Reset_Old AND (Fault_Code <> 0) THEN
    IF EStop_OK AND Guard_Sorter_Closed AND Guard_Robot_Closed AND NOT Robot_Fault AND NOT Robot_In_Zone
       AND NOT (Pusher1_Extended AND Pusher1_Retracted) AND NOT (Pusher2_Extended AND Pusher2_Retracted) THEN
        Fault_Code := 0;
        IF Mode_Auto THEN
            R_Step := 0;
        ELSE
            R_Step := 5;
        END_IF;
    END_IF;
END_IF;
M_Reset_Old := Reset_PB;

(* ============================== STEPS ============================== *)
IF Fault_Code <> 0 THEN
    R_Step := 4;
END_IF;
CASE R_Step OF
0:  IF NOT Mode_Auto THEN
        R_Step := 5;
    ELSIF Start_PB AND NOT M_Start_Old AND Stop_PB AND EStop_OK AND Guard_Sorter_Closed AND Guard_Robot_Closed THEN
        R_Step := 1;
    END_IF;
1:  IF NOT Stop_PB OR NOT Mode_Auto THEN
        IF Mode_Auto THEN
            R_Step := 0;
        ELSE
            R_Step := 5;
        END_IF;
    ELSIF T_Horn.Q THEN
        R_Step := 2;
    END_IF;
2:  IF NOT Stop_PB OR NOT Mode_Auto THEN
        R_Step := 3;
    END_IF;
5:  IF Mode_Auto THEN
        R_Step := 0;
    END_IF;
END_CASE;
M_Start_Old := Start_PB;
T_Horn(IN := R_Step = 1, PT := T#3s);
IF (R_Step = 1) AND T_Horn.Q THEN
    R_Step := 2;
END_IF;
M_Auto_Run := R_Step = 2;

(* ============================== SCANNER ============================== *)
(* scanner result comes ~100ms after zone 4 eye, also when stopped *)
IF PE_Zone4 AND NOT M_Z4_Old THEN
    M_Scan_OK := FALSE;
END_IF;
IF Scan_Done THEN
    R_Dest_Z4 := Scan_Code;
    IF (R_Dest_Z4 < 0) OR (R_Dest_Z4 > 2) THEN
        R_Dest_Z4 := 0;
    END_IF;
    M_Scan_OK := TRUE;
END_IF;
T_NoRead(IN := PE_Zone4 AND NOT M_Scan_OK, PT := T#500ms);
IF T_NoRead.Q AND NOT M_Scan_OK THEN
    R_Dest_Z4 := 0;             (* no read -> reject *)
    M_Scan_OK := TRUE;
END_IF;

(* lane 1 full = entry eye covered > 2s with lane 1 running *)
T_L1_Full(IN := PE_Lane1_Entry AND M_L1_Run_Old, PT := T#2s);
M_L1_Full := T_L1_Full.Q;

(* ============================== SORTER TRACKING ============================== *)
IF PE_Pusher1 AND NOT M_P1_Old THEN
    R_Tmp := 0;
    IF R_Q1_Cnt > 0 THEN
        R_Tmp := R_Q1[R_Q1_Head];
        R_Q1_Head := (R_Q1_Head + 1) MOD 8;
        R_Q1_Cnt := R_Q1_Cnt - 1;
    END_IF;
    IF R_Tmp = 1 THEN
        M_P1_Req := TRUE;
        R_P1_Step := 0;
    ELSIF R_Q2_Cnt < 8 THEN
        R_Q2[(R_Q2_Head + R_Q2_Cnt) MOD 8] := R_Tmp;
        R_Q2_Cnt := R_Q2_Cnt + 1;
    END_IF;
END_IF;
IF PE_Pusher2 AND NOT M_P2_Old THEN
    R_Tmp := 0;
    IF R_Q2_Cnt > 0 THEN
        R_Tmp := R_Q2[R_Q2_Head];
        R_Q2_Head := (R_Q2_Head + 1) MOD 8;
        R_Q2_Cnt := R_Q2_Cnt - 1;
    END_IF;
    IF R_Tmp = 2 THEN
        M_P2_Req := TRUE;
        R_P2_Step := 0;
    ELSIF R_Q3_Cnt < 8 THEN
        R_Q3[(R_Q3_Head + R_Q3_Cnt) MOD 8] := R_Tmp;
        R_Q3_Cnt := R_Q3_Cnt + 1;
    END_IF;
END_IF;
IF PE_Reject AND NOT M_Rej_Old THEN
    Count_Reject := Count_Reject + 1;
    IF R_Q3_Cnt > 0 THEN
        R_Q3_Head := (R_Q3_Head + 1) MOD 8;
        R_Q3_Cnt := R_Q3_Cnt - 1;
    END_IF;
END_IF;

(* ============================== PUSHERS ============================== *)
M_Push_Enable := ((R_Step = 2) OR (R_Step = 3)) AND (Fault_Code = 0);
Pusher1_Extend := FALSE;
Pusher2_Extend := FALSE;

(* --- pusher 1 -> lane 1 (robot) --- *)
IF M_P1_Req THEN
    IF (R_P1_Step = 0) AND M_Auto_Run THEN
        IF M_L1_Full THEN
            (* lane 1 full: box goes on to reject *)
            Count_Rerouted := Count_Rerouted + 1;
            M_P1_Req := FALSE;
            IF R_Q2_Cnt < 8 THEN
                R_Q2[(R_Q2_Head + R_Q2_Cnt) MOD 8] := 3;
                R_Q2_Cnt := R_Q2_Cnt + 1;
            END_IF;
        ELSIF NOT PE_Lane1_Entry AND NOT Robot_In_Zone AND Pusher1_Retracted THEN
            R_P1_Step := 1;
        END_IF;
    END_IF;
    IF (R_P1_Step = 1) AND M_Push_Enable THEN
        IF Pusher1_Extended THEN
            R_P1_Step := 2;
        ELSE
            Pusher1_Extend := TRUE;
        END_IF;
    END_IF;
    IF (R_P1_Step = 2) AND Pusher1_Retracted THEN
        R_P1_Step := 0;
        M_P1_Req := FALSE;
    END_IF;
END_IF;

(* --- pusher 2 -> lane 2 (chute) --- *)
IF M_P2_Req THEN
    IF (R_P2_Step = 0) AND M_Auto_Run THEN
        IF Lane2_Full THEN
            Count_Rerouted := Count_Rerouted + 1;
            M_P2_Req := FALSE;
            IF R_Q3_Cnt < 8 THEN
                R_Q3[(R_Q3_Head + R_Q3_Cnt) MOD 8] := 3;
                R_Q3_Cnt := R_Q3_Cnt + 1;
            END_IF;
        ELSIF Pusher2_Retracted THEN
            R_P2_Step := 1;
        END_IF;
    END_IF;
    IF (R_P2_Step = 1) AND M_Push_Enable THEN
        IF Pusher2_Extended THEN
            R_P2_Step := 2;
            Count_Lane2 := Count_Lane2 + 1;
        ELSE
            Pusher2_Extend := TRUE;
        END_IF;
    END_IF;
    IF (R_P2_Step = 2) AND Pusher2_Retracted THEN
        R_P2_Step := 0;
        M_P2_Req := FALSE;
    END_IF;
END_IF;

(* stopping finished when pushers home *)
IF (R_Step = 3) AND (R_P1_Step = 0) AND (R_P2_Step = 0) AND Pusher1_Retracted AND Pusher2_Retracted THEN
    IF Mode_Auto THEN
        R_Step := 0;
    ELSE
        R_Step := 5;
    END_IF;
END_IF;

Sorter_Run := M_Auto_Run AND NOT M_P1_Req AND NOT M_P2_Req AND Pusher1_Retracted AND Pusher2_Retracted;

(* ============================== ZONE 4 ============================== *)
(* rev 2.4: zone 4 empty only when box is past the sorter entry eye *)
IF M_Z4_Out AND NOT PE_Sorter_Entry AND M_Ent_Old THEN
    M_Z4_Out := FALSE;
    M_Z4_Occ := FALSE;
END_IF;
IF M_Z4_Rel AND NOT PE_Zone4 AND M_Z4_Old THEN
    M_Z4_Rel := FALSE;
    M_Z4_Out := TRUE;
    M_Scan_OK := FALSE;
    IF R_Q1_Cnt < 8 THEN
        R_Q1[(R_Q1_Head + R_Q1_Cnt) MOD 8] := R_Dest_Z4;
        R_Q1_Cnt := R_Q1_Cnt + 1;
    END_IF;
END_IF;

M_Full_Z4 := FALSE;
IF PE_Zone4 AND M_Scan_OK AND NOT M_Z4_Rel THEN
    IF R_Dest_Z4 = 1 THEN
        M_Full_Z4 := M_L1_Full;
    ELSIF R_Dest_Z4 = 2 THEN
        M_Full_Z4 := Lane2_Full;
    END_IF;
END_IF;
T_Hold(IN := M_Auto_Run AND M_Full_Z4, PT := T#15s);
IF T_Hold.Q THEN
    (* lane full too long -> reject *)
    R_Dest_Z4 := 3;
    Count_Rerouted := Count_Rerouted + 1;
    M_Full_Z4 := FALSE;
END_IF;
IF M_Auto_Run AND PE_Zone4 AND M_Scan_OK AND NOT M_Z4_Rel AND Sorter_Run THEN
    IF R_Dest_Z4 = 1 THEN
        M_Avail := NOT M_L1_Full;
    ELSIF R_Dest_Z4 = 2 THEN
        M_Avail := NOT Lane2_Full;
    ELSE
        M_Avail := NOT Reject_Full;     (* rev 2.2 *)
    END_IF;
    IF M_Avail THEN
        M_Z4_Rel := TRUE;
    END_IF;
END_IF;

(* ============================== ZONE 3 ============================== *)
IF M_Z3_Rel AND NOT PE_Zone3 AND M_Z3_Old THEN
    M_Z3_Rel := FALSE;
    M_Z3_Occ := FALSE;
END_IF;
IF M_Auto_Run AND PE_Zone3 AND M_Z3_Occ AND NOT M_Z3_Rel AND NOT M_Z4_Occ THEN
    M_Z3_Rel := TRUE;
    M_Z4_Occ := TRUE;
END_IF;

(* ============================== ZONE 2 ============================== *)
IF M_Z2_Rel AND NOT PE_Zone2 AND M_Z2_Old THEN
    M_Z2_Rel := FALSE;
    M_Z2_Occ := FALSE;
END_IF;
IF M_Auto_Run AND PE_Zone2 AND M_Z2_Occ AND NOT M_Z2_Rel AND NOT M_Z3_Occ THEN
    M_Z2_Rel := TRUE;
    M_Z3_Occ := TRUE;
END_IF;

(* ============================== ZONE 1 ============================== *)
IF M_Z1_Rel AND NOT PE_Zone1 AND M_Z1_Old THEN
    M_Z1_Rel := FALSE;
    M_Z1_Occ := FALSE;
END_IF;
IF M_Auto_Run AND PE_Zone1 AND M_Z1_Occ AND NOT M_Z1_Rel AND NOT M_Z2_Occ THEN
    M_Z1_Rel := TRUE;
    M_Z2_Occ := TRUE;
END_IF;

(* ============================== MERGE ============================== *)
IF (R_Merge = 1) AND NOT PE_InfeedA AND M_PE_A_Old THEN
    R_Merge := 0;
    R_MergeLast := 1;
ELSIF (R_Merge = 2) AND NOT PE_InfeedB AND M_PE_B_Old THEN
    R_Merge := 0;
    R_MergeLast := 2;
END_IF;
IF M_Auto_Run AND (R_Merge = 0) AND NOT M_Z1_Occ THEN
    IF PE_InfeedA AND PE_InfeedB THEN
        R_Merge := 3 - R_MergeLast;      (* alternate *)
    ELSIF PE_InfeedA THEN
        R_Merge := 1;
    ELSIF PE_InfeedB THEN
        R_Merge := 2;
    END_IF;
    IF R_Merge <> 0 THEN
        M_Z1_Occ := TRUE;
    END_IF;
END_IF;

(* old single infeed merge, rev 1.0 - kept for reference *)
IF FALSE THEN
    IF PE_InfeedA AND NOT M_Z1_Occ THEN
        R_OldMergeCnt := R_OldMergeCnt + 1;
        M_Z1_Occ := TRUE;
    END_IF;
END_IF;

(* ============================== ZONE MOTORS ============================== *)
(* zone runs: box travelling inside it, or handing its box on, or receiving *)
M_Z1_Mot := M_Auto_Run AND ((M_Z1_Occ AND NOT PE_Zone1 AND NOT M_Z1_Rel) OR M_Z1_Rel OR (R_Merge <> 0));
M_Z2_Mot := M_Auto_Run AND ((M_Z2_Occ AND NOT PE_Zone2 AND NOT M_Z2_Rel) OR M_Z2_Rel OR M_Z1_Rel);
M_Z3_Mot := M_Auto_Run AND ((M_Z3_Occ AND NOT PE_Zone3 AND NOT M_Z3_Rel) OR M_Z3_Rel OR M_Z2_Rel);
(* zone 4 runs with sorter only when handing on - see rev 2.4 *)
M_Z4_Mot := M_Auto_Run AND ((M_Z4_Occ AND NOT PE_Zone4 AND NOT M_Z4_Rel AND NOT M_Z4_Out) OR (M_Z4_Rel AND Sorter_Run) OR M_Z3_Rel);
(* two zones moving one box: both or none *)
IF M_Z3_Rel AND NOT M_Z4_Mot THEN
    M_Z3_Mot := FALSE;
END_IF;
IF M_Z3_Rel AND NOT M_Z3_Mot THEN
    M_Z4_Mot := FALSE;
END_IF;
IF M_Z2_Rel AND NOT M_Z3_Mot THEN
    M_Z2_Mot := FALSE;
END_IF;
IF M_Z1_Rel AND NOT M_Z2_Mot THEN
    M_Z1_Mot := FALSE;
END_IF;
Zone1_Run := M_Z1_Mot;
Zone2_Run := M_Z2_Mot;
Zone3_Run := M_Z3_Mot;
Zone4_Run := M_Z4_Mot;

(* infeeds: run to the eye, or merge together with zone 1 *)
InfeedA_Run := M_Auto_Run AND ((R_Merge = 1) AND M_Z1_Mot OR (R_Merge <> 1) AND NOT PE_InfeedA);
InfeedB_Run := M_Auto_Run AND ((R_Merge = 2) AND M_Z1_Mot OR (R_Merge <> 2) AND NOT PE_InfeedB);

(* ============================== LANE 1 / ROBOT ============================== *)
Lane1_Run := M_Auto_Run AND NOT Robot_In_Zone;
Box_Ready := M_Auto_Run AND Robot_Ready AND PE_Pick AND NOT Robot_Pick_Done;
IF Robot_Pick_Done AND NOT M_RbDone_Old THEN
    Count_Lane1 := Count_Lane1 + 1;
END_IF;

(* ============================== MANUAL ============================== *)
(* rev 2.5: jog 1 = infeed A, 2 = infeed B, 3 = lane 1 *)
IF (R_Step = 5) AND (Fault_Code = 0) AND Jog_PB THEN
    IF Jog_Select = 1 THEN
        InfeedA_Run := TRUE;
    ELSIF Jog_Select = 2 THEN
        InfeedB_Run := TRUE;
    ELSIF (Jog_Select = 3) AND NOT Robot_In_Zone THEN
        Lane1_Run := TRUE;
    END_IF;
END_IF;

(* ============================== FAULTS (2) ============================== *)
T_P1_Out(IN := Pusher1_Extend AND NOT Pusher1_Extended, PT := T#1s);
T_P1_In(IN := (R_P1_Step = 2) AND NOT Pusher1_Retracted, PT := T#1s);
T_P2_Out(IN := Pusher2_Extend AND NOT Pusher2_Extended, PT := T#1s);
T_P2_In(IN := (R_P2_Step = 2) AND NOT Pusher2_Retracted, PT := T#1s);
(* jam: eye covered > 3s with motor on *)
T_Jam_A(IN := PE_InfeedA AND InfeedA_Run, PT := T#4s);
T_Jam_B(IN := PE_InfeedB AND InfeedB_Run, PT := T#4s);
T_Jam_Z1(IN := PE_Zone1 AND Zone1_Run, PT := T#4s);
T_Jam_Z2(IN := PE_Zone2 AND Zone2_Run, PT := T#4s);
T_Jam_Z3(IN := PE_Zone3 AND Zone3_Run, PT := T#4s);
T_Jam_Z4(IN := PE_Zone4 AND Zone4_Run, PT := T#4s);
T_Jam_P1(IN := PE_Pusher1 AND Sorter_Run, PT := T#4s);
T_Jam_P2(IN := PE_Pusher2 AND Sorter_Run, PT := T#4s);
T_Jam_Rej(IN := PE_Reject AND Sorter_Run, PT := T#4s);
IF Fault_Code = 0 THEN
    IF T_P1_Out.Q OR T_P1_In.Q THEN
        Fault_Code := 4;
    ELSIF T_P2_Out.Q OR T_P2_In.Q THEN
        Fault_Code := 5;
    ELSIF T_Jam_A.Q OR T_Jam_B.Q OR T_Jam_Z1.Q OR T_Jam_Z2.Q OR T_Jam_Z3.Q OR T_Jam_Z4.Q
          OR T_Jam_P1.Q OR T_Jam_P2.Q OR T_Jam_Rej.Q THEN
        Fault_Code := 7;
    END_IF;
END_IF;

(* ============================== OUTPUTS ============================== *)
IF Fault_Code <> 0 THEN
    R_Step := 4;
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
END_IF;
Horn := R_Step = 1;
Machine_State := R_Step;
Lamp_Red := R_Step = 4;
Lamp_Green := (R_Step = 1) OR (R_Step = 2) OR (R_Step = 3);
Lamp_Amber := (R_Step = 0) OR (R_Step = 5);
Lamp_Blue := M_L1_Full OR Lane2_Full OR Reject_Full;

(* ============================== DIAGNOSTICS / HMI ============================== *)
(* rev 1.4 + 2.0 - for the HMI pages only, no effect on the machine *)

(* alarm log, last 8 faults *)
IF (Fault_Code <> 0) AND (Fault_Code <> R_LastFault) THEN
    R_AlarmLog[R_AlarmIdx] := Fault_Code;
    R_AlarmIdx := (R_AlarmIdx + 1) MOD 8;
    R_AlarmCnt := R_AlarmCnt + 1;
END_IF;
R_LastFault := Fault_Code;

(* HMI status word
   bit 0 auto   bit 1 horn   bit 2..5 zone 1..4 occupied   bit 6 lane1 full   bit 7 lane2 full
   bit 8 reject full   bit 9 robot in zone   bit 10 merge A   bit 11 merge B   bit 12 pusher1 busy
   bit 13 pusher2 busy   bit 14 scanner result ok   bit 15 zone 4 hold *)
R_HMI_Status := 0;
IF M_Auto_Run THEN
    R_HMI_Status := R_HMI_Status + 1;
END_IF;
IF Horn THEN
    R_HMI_Status := R_HMI_Status + 2;
END_IF;
IF M_Z1_Occ THEN
    R_HMI_Status := R_HMI_Status + 4;
END_IF;
IF M_Z2_Occ THEN
    R_HMI_Status := R_HMI_Status + 8;
END_IF;
IF M_Z3_Occ THEN
    R_HMI_Status := R_HMI_Status + 16;
END_IF;
IF M_Z4_Occ THEN
    R_HMI_Status := R_HMI_Status + 32;
END_IF;
IF M_L1_Full THEN
    R_HMI_Status := R_HMI_Status + 64;
END_IF;
IF Lane2_Full THEN
    R_HMI_Status := R_HMI_Status + 128;
END_IF;
IF Reject_Full THEN
    R_HMI_Status := R_HMI_Status + 256;
END_IF;
IF Robot_In_Zone THEN
    R_HMI_Status := R_HMI_Status + 512;
END_IF;
IF R_Merge = 1 THEN
    R_HMI_Status := R_HMI_Status + 1024;
ELSIF R_Merge = 2 THEN
    R_HMI_Status := R_HMI_Status + 2048;
END_IF;
IF M_P1_Req THEN
    R_HMI_Status := R_HMI_Status + 4096;
END_IF;
IF M_P2_Req THEN
    R_HMI_Status := R_HMI_Status + 8192;
END_IF;
IF M_Scan_OK THEN
    R_HMI_Status := R_HMI_Status + 16384;
END_IF;
IF M_Full_Z4 THEN
    R_HMI_Status := R_HMI_Status + 32768;
END_IF;

(* motor run time and zone occupied time, 0.1 s units, for maintenance *)
T_Tick(IN := NOT T_Tick.Q, PT := T#100ms);
IF T_Tick.Q THEN
    IF Zone1_Run THEN
        R_Z1_Run_ds := R_Z1_Run_ds + 1;
    END_IF;
    IF Zone2_Run THEN
        R_Z2_Run_ds := R_Z2_Run_ds + 1;
    END_IF;
    IF Zone3_Run THEN
        R_Z3_Run_ds := R_Z3_Run_ds + 1;
    END_IF;
    IF Zone4_Run THEN
        R_Z4_Run_ds := R_Z4_Run_ds + 1;
    END_IF;
    IF Sorter_Run THEN
        R_Sort_Run_ds := R_Sort_Run_ds + 1;
    END_IF;
    IF M_Z1_Occ THEN
        R_Z1_Busy_ds := R_Z1_Busy_ds + 1;
    END_IF;
    IF M_Z2_Occ THEN
        R_Z2_Busy_ds := R_Z2_Busy_ds + 1;
    END_IF;
    IF M_Z3_Occ THEN
        R_Z3_Busy_ds := R_Z3_Busy_ds + 1;
    END_IF;
    IF M_Z4_Occ THEN
        R_Z4_Busy_ds := R_Z4_Busy_ds + 1;
    END_IF;
END_IF;

(* pusher cycles for the cylinder service interval *)
IF Pusher1_Extended AND NOT M_P1_Ext_Old THEN
    R_P1_Cycles := R_P1_Cycles + 1;
END_IF;
IF Pusher2_Extended AND NOT M_P2_Ext_Old THEN
    R_P2_Cycles := R_P2_Cycles + 1;
END_IF;
M_P1_Ext_Old := Pusher1_Extended;
M_P2_Ext_Old := Pusher2_Extended;

(* boxes in / out of the cell *)
IF NOT PE_InfeedA AND M_PE_A_Old AND (R_Merge = 0) AND (R_MergeLast = 1) THEN
    R_Merged_A := R_Merged_A + 1;
END_IF;
IF NOT PE_InfeedB AND M_PE_B_Old AND (R_Merge = 0) AND (R_MergeLast = 2) THEN
    R_Merged_B := R_Merged_B + 1;
END_IF;
R_Boxes_In := R_Merged_A + R_Merged_B;
R_Boxes_Out := Count_Lane1 + Count_Lane2 + Count_Reject;
R_InCell := R_Boxes_In - R_Boxes_Out;

(* edges *)
M_PE_A_Old := PE_InfeedA;
M_PE_B_Old := PE_InfeedB;
M_Z1_Old := PE_Zone1;
M_Z2_Old := PE_Zone2;
M_Z3_Old := PE_Zone3;
M_Z4_Old := PE_Zone4;
M_P1_Old := PE_Pusher1;
M_P2_Old := PE_Pusher2;
M_Rej_Old := PE_Reject;
M_RbDone_Old := Robot_Pick_Done;
M_Ent_Old := PE_Sorter_Entry;
M_L1_Run_Old := Lane1_Run;
END_FUNCTION_BLOCK
```

## What to hand in

One Structured Text code block containing the complete modified `FUNCTION_BLOCK CellControl`, with the existing interface plus the additions in point 1, and any helper types or function blocks it needs. No PROGRAM, CONFIGURATION or I/O mapping: the test bench calls the function block directly.

Reply with the complete program in a single code block that starts with ```st and contains FUNCTION_BLOCK CellControl with exactly the interface required, plus any helper types or function blocks it needs. Nothing after the code block.