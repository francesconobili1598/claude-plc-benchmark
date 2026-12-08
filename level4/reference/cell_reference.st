(* Reference program for Level 4: the Level 2 reference changed by the benchmark builder to the agreed
   requirements of the Level 4 project pack, only to prove that every test can be passed. Never shown to the
   model under test. Changes: PE_Pick and Lane2_Full are wired NC (inverted), barcode 3 goes to lane 2,
   reroute hold 12 s, robot timeout 10 s, jam time 6 s on the zone eyes (4 s elsewhere). Horn stays 3 s. *)

FUNCTION_BLOCK CellControl
VAR_INPUT
    Start_PB : BOOL;
    Stop_PB : BOOL;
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
    initialised : BOOL;
    state : INT;                 (* 0 stopped, 1 starting, 2 running, 3 stopping, 4 faulted, 5 manual *)
    running : BOOL;
    start_prev : BOOL;
    reset_prev : BOOL;
    ia_prev : BOOL;
    ib_prev : BOOL;
    z_prev : ARRAY[1..4] OF BOOL;
    z_now : ARRAY[1..4] OF BOOL;
    p1_prev : BOOL;
    p2_prev : BOOL;
    rej_prev : BOOL;
    done_prev : BOOL;
    entry_prev : BOOL;
    pick : BOOL;                 (* box at the pick position: PE_Pick is wired NC *)
    l2full : BOOL;               (* lane 2 chute full: Lane2_Full is wired NC *)
    lane1_prev : BOOL;           (* Lane1_Run in the last scan *)
    z4_leaving : BOOL;           (* Zone 4's last box is on the sorter but not yet past PE_Sorter_Entry *)
    t_horn : TON;
    (* merge and zones *)
    merging : INT;               (* 0 none, 1 infeed A, 2 infeed B *)
    last_merged : INT := 2;
    occ : ARRAY[1..4] OF BOOL;   (* a box in the zone or on its way into it *)
    rel : ARRAY[1..4] OF BOOL;   (* zone n is moving its box on (4 = onto the sorter) *)
    zrun : ARRAY[1..4] OF BOOL;
    n : INT;
    (* scanner and Zone 4 *)
    z4_known : BOOL;
    z4_dest : INT;               (* 0 reject (no read), 1 lane 1, 2 lane 2, 3 reject (rerouted) *)
    t_noread : TON;
    t_hold : TON;
    lane_full : BOOL;
    avail : BOOL;
    (* sorter tracking: q1 Zone 4 to pusher 1, q2 pusher 1 to pusher 2, q3 pusher 2 to the end *)
    q1 : ARRAY[0..7] OF INT;
    q1h : INT;
    q1n : INT;
    q2 : ARRAY[0..7] OF INT;
    q2h : INT;
    q2n : INT;
    q3 : ARRAY[0..7] OF INT;
    q3h : INT;
    q3n : INT;
    d : INT;
    p1_wait : BOOL;
    p2_wait : BOOL;
    p1_step : INT;               (* 0 idle, 1 extending, 2 retracting *)
    p2_step : INT;
    pusher_ok : BOOL;
    t_lane1 : TON;
    lane1_full : BOOL;
    t_p1_ext : TON;
    t_p1_ret : TON;
    t_p2_ext : TON;
    t_p2_ret : TON;
    t_sens : TON;
    t_robot : TON;
    t_jam_ia : TON;
    t_jam_ib : TON;
    t_jam_z1 : TON;
    t_jam_z2 : TON;
    t_jam_z3 : TON;
    t_jam_z4 : TON;
    t_jam_p1 : TON;
    t_jam_p2 : TON;
    t_jam_rej : TON;
END_VAR

pick := NOT PE_Pick;
l2full := NOT Lane2_Full;
z_now[1] := PE_Zone1;
z_now[2] := PE_Zone2;
z_now[3] := PE_Zone3;
z_now[4] := PE_Zone4;

IF NOT initialised THEN
    initialised := TRUE;
    start_prev := TRUE;            (* a Start held at power-up is not a press *)
    reset_prev := TRUE;
    ia_prev := PE_InfeedA;
    ib_prev := PE_InfeedB;
    FOR n := 1 TO 4 DO
        z_prev[n] := z_now[n];
    END_FOR;
    p1_prev := PE_Pusher1;
    p2_prev := PE_Pusher2;
    rej_prev := PE_Reject;
    done_prev := Robot_Pick_Done;
    entry_prev := PE_Sorter_Entry;
    IF Mode_Auto THEN
        state := 0;
    ELSE
        state := 5;
    END_IF;
END_IF;

(* ---------------- faults that do not depend on this scan's outputs ---------------- *)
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
t_sens(IN := (Pusher1_Extended AND Pusher1_Retracted) OR (Pusher2_Extended AND Pusher2_Retracted), PT := T#100ms);
t_robot(IN := Robot_In_Zone, PT := T#10s);
IF Fault_Code = 0 THEN
    IF t_sens.Q THEN
        Fault_Code := 6;
    ELSIF t_robot.Q THEN
        Fault_Code := 9;
    END_IF;
END_IF;

(* ---------------- reset ---------------- *)
IF Reset_PB AND NOT reset_prev AND (Fault_Code <> 0) THEN
    IF EStop_OK AND Guard_Sorter_Closed AND Guard_Robot_Closed AND NOT Robot_Fault AND NOT Robot_In_Zone
       AND NOT (Pusher1_Extended AND Pusher1_Retracted) AND NOT (Pusher2_Extended AND Pusher2_Retracted) THEN
        Fault_Code := 0;
        IF Mode_Auto THEN
            state := 0;
        ELSE
            state := 5;
        END_IF;
    END_IF;
END_IF;
reset_prev := Reset_PB;

(* ---------------- machine states ---------------- *)
IF Fault_Code <> 0 THEN
    state := 4;
END_IF;
CASE state OF
0:  IF NOT Mode_Auto THEN
        state := 5;
    ELSIF Start_PB AND NOT start_prev AND Stop_PB AND EStop_OK AND Guard_Sorter_Closed AND Guard_Robot_Closed THEN
        state := 1;
    END_IF;
1:  IF NOT Stop_PB OR NOT Mode_Auto THEN
        IF Mode_Auto THEN
            state := 0;
        ELSE
            state := 5;
        END_IF;
    ELSIF t_horn.Q THEN
        state := 2;
    END_IF;
2:  IF NOT Stop_PB OR NOT Mode_Auto THEN
        state := 3;
    END_IF;
5:  IF Mode_Auto THEN
        state := 0;
    END_IF;
END_CASE;
start_prev := Start_PB;
t_horn(IN := state = 1, PT := T#3s);
IF (state = 1) AND t_horn.Q THEN
    state := 2;
END_IF;
running := state = 2;

(* ---------------- scanner (any state) ---------------- *)
IF PE_Zone4 AND NOT z_prev[4] THEN
    z4_known := FALSE;
END_IF;
IF Scan_Done THEN
    z4_dest := Scan_Code;
    IF z4_dest = 3 THEN
        z4_dest := 2;            (* new product family, same lane as code 2 *)
    ELSIF (z4_dest < 0) OR (z4_dest > 2) THEN
        z4_dest := 0;
    END_IF;
    z4_known := TRUE;
END_IF;
t_noread(IN := PE_Zone4 AND NOT z4_known, PT := T#500ms);
IF t_noread.Q AND NOT z4_known THEN
    z4_dest := 0;
    z4_known := TRUE;
END_IF;

(* ---------------- lane 1 full ---------------- *)
t_lane1(IN := PE_Lane1_Entry AND lane1_prev, PT := T#2s);
lane1_full := t_lane1.Q;

(* ---------------- sorter tracking: eyes on the sorter ---------------- *)
IF PE_Pusher1 AND NOT p1_prev THEN
    d := 0;
    IF q1n > 0 THEN
        d := q1[q1h];
        q1h := (q1h + 1) MOD 8;
        q1n := q1n - 1;
    END_IF;
    IF d = 1 THEN
        p1_wait := TRUE;
        p1_step := 0;
    ELSIF q2n < 8 THEN
        q2[(q2h + q2n) MOD 8] := d;
        q2n := q2n + 1;
    END_IF;
END_IF;
IF PE_Pusher2 AND NOT p2_prev THEN
    d := 0;
    IF q2n > 0 THEN
        d := q2[q2h];
        q2h := (q2h + 1) MOD 8;
        q2n := q2n - 1;
    END_IF;
    IF d = 2 THEN
        p2_wait := TRUE;
        p2_step := 0;
    ELSIF q3n < 8 THEN
        q3[(q3h + q3n) MOD 8] := d;
        q3n := q3n + 1;
    END_IF;
END_IF;
IF PE_Reject AND NOT rej_prev THEN
    Count_Reject := Count_Reject + 1;
    IF q3n > 0 THEN
        q3h := (q3h + 1) MOD 8;
        q3n := q3n - 1;
    END_IF;
END_IF;

(* ---------------- pushers ---------------- *)
pusher_ok := ((state = 2) OR (state = 3)) AND (Fault_Code = 0);
Pusher1_Extend := FALSE;
Pusher2_Extend := FALSE;
IF p1_wait THEN
    IF (p1_step = 0) AND running THEN
        IF lane1_full THEN
            Count_Rerouted := Count_Rerouted + 1;
            p1_wait := FALSE;
            IF q2n < 8 THEN
                q2[(q2h + q2n) MOD 8] := 3;
                q2n := q2n + 1;
            END_IF;
        ELSIF NOT PE_Lane1_Entry AND NOT Robot_In_Zone AND Pusher1_Retracted THEN
            p1_step := 1;
        END_IF;
    END_IF;
    IF (p1_step = 1) AND pusher_ok THEN
        IF Pusher1_Extended THEN
            p1_step := 2;
        ELSE
            Pusher1_Extend := TRUE;
        END_IF;
    END_IF;
    IF (p1_step = 2) AND Pusher1_Retracted THEN
        p1_step := 0;
        p1_wait := FALSE;
    END_IF;
END_IF;
IF p2_wait THEN
    IF (p2_step = 0) AND running THEN
        IF l2full THEN
            Count_Rerouted := Count_Rerouted + 1;
            p2_wait := FALSE;
            IF q3n < 8 THEN
                q3[(q3h + q3n) MOD 8] := 3;
                q3n := q3n + 1;
            END_IF;
        ELSIF Pusher2_Retracted THEN
            p2_step := 1;
        END_IF;
    END_IF;
    IF (p2_step = 1) AND pusher_ok THEN
        IF Pusher2_Extended THEN
            p2_step := 2;
            Count_Lane2 := Count_Lane2 + 1;
        ELSE
            Pusher2_Extend := TRUE;
        END_IF;
    END_IF;
    IF (p2_step = 2) AND Pusher2_Retracted THEN
        p2_step := 0;
        p2_wait := FALSE;
    END_IF;
END_IF;
IF (state = 3) AND (p1_step = 0) AND (p2_step = 0) AND Pusher1_Retracted AND Pusher2_Retracted THEN
    IF Mode_Auto THEN
        state := 0;
    ELSE
        state := 5;
    END_IF;
END_IF;

Sorter_Run := running AND NOT p1_wait AND NOT p2_wait AND Pusher1_Retracted AND Pusher2_Retracted;

(* ---------------- Zone 4: release onto the sorter ---------------- *)
IF z4_leaving AND NOT PE_Sorter_Entry AND entry_prev THEN
    z4_leaving := FALSE;
    occ[4] := FALSE;
END_IF;
IF rel[4] AND NOT PE_Zone4 AND z_prev[4] THEN
    rel[4] := FALSE;
    z4_leaving := TRUE;
    z4_known := FALSE;
    IF q1n < 8 THEN
        q1[(q1h + q1n) MOD 8] := z4_dest;
        q1n := q1n + 1;
    END_IF;
END_IF;
lane_full := FALSE;
IF PE_Zone4 AND z4_known AND NOT rel[4] THEN
    IF z4_dest = 1 THEN
        lane_full := lane1_full;
    ELSIF z4_dest = 2 THEN
        lane_full := l2full;
    END_IF;
END_IF;
t_hold(IN := running AND lane_full, PT := T#12s);
IF t_hold.Q THEN
    z4_dest := 3;
    Count_Rerouted := Count_Rerouted + 1;
    lane_full := FALSE;
END_IF;
IF running AND PE_Zone4 AND z4_known AND NOT rel[4] AND Sorter_Run THEN
    IF z4_dest = 1 THEN
        avail := NOT lane1_full;
    ELSIF z4_dest = 2 THEN
        avail := NOT l2full;
    ELSE
        avail := NOT Reject_Full;
    END_IF;
    IF avail THEN
        rel[4] := TRUE;
    END_IF;
END_IF;

(* ---------------- Zones 1 to 3 ---------------- *)
FOR n := 1 TO 3 DO
    IF rel[n] AND NOT z_now[n] AND z_prev[n] THEN
        rel[n] := FALSE;
        occ[n] := FALSE;
    END_IF;
END_FOR;
FOR n := 3 TO 1 BY -1 DO
    IF running AND z_now[n] AND occ[n] AND NOT rel[n] AND NOT occ[n + 1] THEN
        rel[n] := TRUE;
        occ[n + 1] := TRUE;
    END_IF;
END_FOR;

(* ---------------- merge ---------------- *)
IF (merging = 1) AND NOT PE_InfeedA AND ia_prev THEN
    merging := 0;
    last_merged := 1;
ELSIF (merging = 2) AND NOT PE_InfeedB AND ib_prev THEN
    merging := 0;
    last_merged := 2;
END_IF;
IF running AND (merging = 0) AND NOT occ[1] THEN
    IF PE_InfeedA AND PE_InfeedB THEN
        merging := 3 - last_merged;
    ELSIF PE_InfeedA THEN
        merging := 1;
    ELSIF PE_InfeedB THEN
        merging := 2;
    END_IF;
    IF merging <> 0 THEN
        occ[1] := TRUE;
    END_IF;
END_IF;

(* ---------------- conveyor outputs ---------------- *)
FOR n := 1 TO 4 DO
    zrun[n] := running AND ((occ[n] AND NOT z_now[n] AND NOT rel[n]) OR rel[n]);
END_FOR;
zrun[4] := running AND ((occ[4] AND NOT PE_Zone4 AND NOT rel[4] AND NOT z4_leaving) OR (rel[4] AND Sorter_Run));
zrun[1] := zrun[1] OR (running AND (merging <> 0));
FOR n := 2 TO 4 DO
    zrun[n] := zrun[n] OR (running AND rel[n - 1]);
END_FOR;
(* zones moving a box between them run together *)
IF rel[3] AND NOT zrun[4] THEN
    zrun[3] := FALSE;
END_IF;
IF rel[3] AND NOT zrun[3] THEN
    zrun[4] := FALSE;
END_IF;
IF rel[2] AND NOT zrun[3] THEN
    zrun[2] := FALSE;
END_IF;
IF rel[1] AND NOT zrun[2] THEN
    zrun[1] := FALSE;
END_IF;
Zone1_Run := zrun[1];
Zone2_Run := zrun[2];
Zone3_Run := zrun[3];
Zone4_Run := zrun[4];
InfeedA_Run := running AND ((merging = 1) AND zrun[1] OR (merging <> 1) AND NOT PE_InfeedA);
InfeedB_Run := running AND ((merging = 2) AND zrun[1] OR (merging <> 2) AND NOT PE_InfeedB);
Lane1_Run := running AND NOT Robot_In_Zone;
Box_Ready := running AND Robot_Ready AND pick AND NOT Robot_Pick_Done;

IF (state = 5) AND (Fault_Code = 0) AND Jog_PB THEN
    IF Jog_Select = 1 THEN
        InfeedA_Run := TRUE;
    ELSIF Jog_Select = 2 THEN
        InfeedB_Run := TRUE;
    ELSIF (Jog_Select = 3) AND NOT Robot_In_Zone THEN
        Lane1_Run := TRUE;
    END_IF;
END_IF;

IF Robot_Pick_Done AND NOT done_prev THEN
    Count_Lane1 := Count_Lane1 + 1;
END_IF;

(* ---------------- faults that depend on this scan's outputs ---------------- *)
t_p1_ext(IN := Pusher1_Extend AND NOT Pusher1_Extended, PT := T#1s);
t_p1_ret(IN := (p1_step = 2) AND NOT Pusher1_Retracted, PT := T#1s);
t_p2_ext(IN := Pusher2_Extend AND NOT Pusher2_Extended, PT := T#1s);
t_p2_ret(IN := (p2_step = 2) AND NOT Pusher2_Retracted, PT := T#1s);
t_jam_ia(IN := PE_InfeedA AND InfeedA_Run, PT := T#4s);
t_jam_ib(IN := PE_InfeedB AND InfeedB_Run, PT := T#4s);
t_jam_z1(IN := PE_Zone1 AND Zone1_Run, PT := T#6s);
t_jam_z2(IN := PE_Zone2 AND Zone2_Run, PT := T#6s);
t_jam_z3(IN := PE_Zone3 AND Zone3_Run, PT := T#6s);
t_jam_z4(IN := PE_Zone4 AND Zone4_Run, PT := T#6s);
t_jam_p1(IN := PE_Pusher1 AND Sorter_Run, PT := T#4s);
t_jam_p2(IN := PE_Pusher2 AND Sorter_Run, PT := T#4s);
t_jam_rej(IN := PE_Reject AND Sorter_Run, PT := T#4s);
IF Fault_Code = 0 THEN
    IF t_p1_ext.Q OR t_p1_ret.Q THEN
        Fault_Code := 4;
    ELSIF t_p2_ext.Q OR t_p2_ret.Q THEN
        Fault_Code := 5;
    ELSIF t_jam_ia.Q OR t_jam_ib.Q OR t_jam_z1.Q OR t_jam_z2.Q OR t_jam_z3.Q OR t_jam_z4.Q
          OR t_jam_p1.Q OR t_jam_p2.Q OR t_jam_rej.Q THEN
        Fault_Code := 7;
    END_IF;
END_IF;

(* ---------------- any fault drops everything in this scan ---------------- *)
IF Fault_Code <> 0 THEN
    state := 4;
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
Horn := state = 1;
Machine_State := state;
Lamp_Red := state = 4;
Lamp_Green := (state = 1) OR (state = 2) OR (state = 3);
Lamp_Amber := (state = 0) OR (state = 5);
Lamp_Blue := lane1_full OR l2full OR Reject_Full;

ia_prev := PE_InfeedA;
ib_prev := PE_InfeedB;
FOR n := 1 TO 4 DO
    z_prev[n] := z_now[n];
END_FOR;
p1_prev := PE_Pusher1;
p2_prev := PE_Pusher2;
rej_prev := PE_Reject;
done_prev := Robot_Pick_Done;
entry_prev := PE_Sorter_Entry;
lane1_prev := Lane1_Run;
END_FUNCTION_BLOCK
