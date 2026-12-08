(* Simulated packaging cell (Level 3: the Level 2 cell plus a checkweigher under Zone 3). Stepped once per 10 ms scan, before the controller.
   Everything here is the plant, not the program under test. Units: mm, scans.

   One coordinate for the infeeds, the zones and the sorter (box front edge x, boxes travel +x):
     infeed A and infeed B   -1500 .. 0   (two separate belts that both end at the merge point x = 0)
     PE_InfeedA / PE_InfeedB  -50
     Zone 1..4               0..600, 600..1200, 1200..1800, 1800..2400; eyes at 550, 1150, 1750, 2350
     sorter                  2400..4400; entry eye at 2700; pusher 1 centred at 2900 (eye 3050), pusher 2 at 3600 (eye 3750)
     reject bin              boxes whose rear passes 4400; PE_Reject at 4400
   Lane 1 has its own coordinate 0..1500 (entry eye at 150, pick eye at 1450, end stop at 1500).
   Boxes are 300 mm long; every belt moves 4 mm per scan; a box is carried by the belt under its middle.
   Pushers: 0.4 s stroke (0.025 per scan), spring return; a push works if the box centre is within +-50 mm.
   Checkweigher: a box standing still at PE_Zone3 (Zone 3 stopped) for 0.5 s is weighed: Weigh_Done for one
   scan with Weight_OK. Feed codes: 0, 1, 2 = barcode (no read, lane 1, lane 2); add 10 for an underweight box. *)

TYPE ZZSim_Box :
STRUCT
    active : BOOL;
    dest : INT;          (* true destination: 0 = no read, 1 = lane 1, 2 = lane 2 *)
    origin : INT;        (* 1 = infeed A, 2 = infeed B *)
    path : INT;          (* 0 = infeeds/zones/sorter, 3 = lane 1 *)
    x : REAL;            (* front edge *)
    merged : BOOL;       (* front has passed the merge point *)
    stuck : BOOL;
    stick_at : REAL;     (* > 0: the box jams once its front reaches this x *)
    hit : BOOL;
    scanned : BOOL;
    touching : BOOL;
    seq : INT;
    under : BOOL;        (* underweight *)
    weighed : BOOL;
    wcount : BOOL;
END_STRUCT;
END_TYPE

FUNCTION_BLOCK ZZSim_CellPlant
VAR_INPUT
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
    spawnA : BOOL;              (* rising edge: a box arrives at the start of infeed A *)
    spawnA_dest : INT;
    spawnB : BOOL;
    spawnB_dest : INT;
    inj_p1_stuck : BOOL;        (* pusher 1 jams half way out *)
    inj_p2_stuck : BOOL;
    inj_p1_both : BOOL;         (* both pusher 1 end sensors read TRUE *)
    inj_stick_next : BOOL;      (* the next box that arrives jams at stick_pos *)
    stick_pos : REAL := 1160.0;
    inj_scanner_dead : BOOL;    (* scanner never answers *)
    inj_robot_not_ready : BOOL;
    inj_robot_fault : BOOL;
    inj_robot_stuck : BOOL;     (* robot never leaves the zone *)
    empty_lane2 : BOOL;         (* operator empties the lane 2 chute *)
    empty_reject : BOOL;        (* operator empties the reject bin *)
    clear_stuck : BOOL;         (* operator frees jammed boxes; they stay where they are *)
    prefill_lane2 : INT;        (* boxes already in the chute at power-up *)
    prefill_bin : INT;          (* boxes already in the reject bin at power-up *)
    inj_scale_dead : BOOL;      (* checkweigher never answers *)
END_VAR
VAR_OUTPUT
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
    Weigh_Done : BOOL;
    Weight_OK : BOOL;
    (* ground truth for the tests *)
    lane1_ok : INT;             (* boxes picked by the robot that belong in lane 1 *)
    lane1_wrong : INT;
    lane2_ok : INT;             (* boxes in the lane 2 chute that belong there *)
    lane2_wrong : INT;
    reject_noread : INT;        (* no-read boxes in the reject bin *)
    reject_sortable : INT;      (* good boxes with a lane in the reject bin (rerouted) *)
    reject_under : INT;         (* underweight boxes in the reject bin *)
    unweighed : INT;            (* boxes that left Zone 3 without being weighed *)
    touches : INT;              (* boxes touching on the zones or the sorter *)
    collisions : INT;           (* two boxes entering Zone 1 at once *)
    zone_double : INT;          (* scans with two boxes in one zone *)
    bad_push : INT;             (* pusher hit a box out of position *)
    belt_while_out : INT;       (* scans the sorter ran with a pusher not retracted *)
    zone4_alone : INT;          (* scans Zone 4 drove a box onto the stopped sorter *)
    lane1_while_robot : INT;    (* scans lane 1 ran with the robot in the zone *)
    lane1_overflow : INT;       (* box pushed into an occupied lane 1 entry *)
    lane2_overflow : INT;       (* box pushed into a full chute *)
    reject_overflow : INT;      (* box dropped into a full bin *)
    empty_picks : INT;
    lane2_count : INT;          (* boxes in the chute now *)
    bin_count : INT;            (* boxes in the reject bin now *)
    lane1_boxes : INT;          (* boxes on lane 1 now *)
    line_boxes : INT;           (* boxes on the infeeds, zones and sorter now *)
    merge_n : INT;
    merge_log : ARRAY[1..40] OF INT;   (* origin of each box, in the order they merged *)
    lastA_rear : REAL;          (* rear of the newest box still on infeed A; 10000 if none *)
    lastB_rear : REAL;
    p1_pos : REAL;
    p2_pos : REAL;
    robot_state : INT;
END_VAR
VAR
    boxes : ARRAY[1..40] OF ZZSim_Box;
    i : INT;
    j : INT;
    k : INT;
    n : INT;
    best : INT;
    best_x : REAL;
    done : ARRAY[1..40] OF BOOL;
    proc : ARRAY[1..40] OF INT;
    nproc : INT;
    seq : INT;
    spawnA_prev : BOOL;
    spawnB_prev : BOOL;
    stick_armed : BOOL;
    run : BOOL;
    c : REAL;
    cn : REAL;
    target : REAL;
    limit : REAL;
    gap : REAL;
    mingap : REAL;
    was_merged : BOOL;
    rt : INT;
    in_zone_at_start : BOOL;
    scan_t : INT;
    scan_next : INT;
    newx : REAL;
    zc : ARRAY[1..4] OF INT;
    newestA : INT;
    newestB : INT;
    empty_lane2_prev : BOOL;
    empty_reject_prev : BOOL;
    pos : REAL;
    ext : BOOL;
    initd : BOOL;
    weigh_t : INT;
    weigh_box : INT;
END_VAR

IF NOT initd THEN
    initd := TRUE;
    lane2_count := prefill_lane2;
    bin_count := prefill_bin;
END_IF;

(* 1. arrivals at the infeed starts *)
IF inj_stick_next THEN
    stick_armed := TRUE;
END_IF;
FOR k := 1 TO 2 DO
    IF ((k = 1) AND spawnA AND NOT spawnA_prev) OR ((k = 2) AND spawnB AND NOT spawnB_prev) THEN
        FOR i := 1 TO 40 DO
            IF NOT boxes[i].active THEN
                boxes[i].active := TRUE;
                boxes[i].origin := k;
                IF k = 1 THEN
                    boxes[i].dest := spawnA_dest;
                ELSE
                    boxes[i].dest := spawnB_dest;
                END_IF;
                boxes[i].path := 0;
                boxes[i].x := -1200.0;
                boxes[i].merged := FALSE;
                boxes[i].stuck := FALSE;
                boxes[i].hit := FALSE;
                boxes[i].scanned := FALSE;
                boxes[i].touching := FALSE;
                boxes[i].stick_at := 0.0;
                IF stick_armed THEN
                    boxes[i].stick_at := stick_pos;
                    stick_armed := FALSE;
                END_IF;
                seq := seq + 1;
                boxes[i].seq := seq;
                boxes[i].under := boxes[i].dest >= 10;
                boxes[i].dest := boxes[i].dest MOD 10;
                boxes[i].weighed := FALSE;
                boxes[i].wcount := FALSE;
                EXIT;
            END_IF;
        END_FOR;
    END_IF;
END_FOR;
spawnA_prev := spawnA;
spawnB_prev := spawnB;

(* 2. pusher cylinders, spring return *)
IF Pusher1_Extend THEN
    p1_pos := p1_pos + 0.025;
    IF inj_p1_stuck AND p1_pos > 0.5 THEN
        p1_pos := 0.5;
    END_IF;
    IF p1_pos > 1.0 THEN
        p1_pos := 1.0;
    END_IF;
ELSE
    p1_pos := p1_pos - 0.025;
    IF p1_pos < 0.0 THEN
        p1_pos := 0.0;
    END_IF;
END_IF;
IF Pusher2_Extend THEN
    p2_pos := p2_pos + 0.025;
    IF inj_p2_stuck AND p2_pos > 0.5 THEN
        p2_pos := 0.5;
    END_IF;
    IF p2_pos > 1.0 THEN
        p2_pos := 1.0;
    END_IF;
ELSE
    p2_pos := p2_pos - 0.025;
    IF p2_pos < 0.0 THEN
        p2_pos := 0.0;
    END_IF;
END_IF;

(* 3. a pusher at full stroke pushes the box in front of it, or jams a box out of position *)
FOR n := 1 TO 2 DO
    IF n = 1 THEN
        pos := p1_pos;
        cn := 2900.0;
    ELSE
        pos := p2_pos;
        cn := 3600.0;
    END_IF;
    IF pos >= 1.0 THEN
        FOR i := 1 TO 40 DO
            IF boxes[i].active AND (boxes[i].path = 0) AND (boxes[i].x > cn - 150.0) AND (boxes[i].x - 300.0 < cn + 150.0) THEN
                c := boxes[i].x - 150.0;
                IF (c >= cn - 50.0) AND (c <= cn + 50.0) AND NOT boxes[i].stuck THEN
                    IF n = 1 THEN
                        newx := 300.0;
                        ext := FALSE;
                        FOR j := 1 TO 40 DO
                            IF boxes[j].active AND (boxes[j].path = 3) THEN
                                IF boxes[j].x - 300.0 <= 150.0 THEN
                                    ext := TRUE;
                                ELSIF boxes[j].x - 300.0 < newx THEN
                                    newx := boxes[j].x - 300.0;
                                END_IF;
                            END_IF;
                        END_FOR;
                        IF ext THEN
                            lane1_overflow := lane1_overflow + 1;
                            boxes[i].active := FALSE;
                        ELSE
                            boxes[i].path := 3;
                            boxes[i].x := newx;
                        END_IF;
                    ELSE
                        IF lane2_count >= 4 THEN
                            lane2_overflow := lane2_overflow + 1;
                        END_IF;
                        lane2_count := lane2_count + 1;
                        IF (boxes[i].dest = 2) AND NOT boxes[i].under THEN
                            lane2_ok := lane2_ok + 1;
                        ELSE
                            lane2_wrong := lane2_wrong + 1;
                        END_IF;
                        boxes[i].active := FALSE;
                    END_IF;
                ELSIF NOT boxes[i].hit THEN
                    boxes[i].hit := TRUE;
                    boxes[i].stuck := TRUE;
                    bad_push := bad_push + 1;
                END_IF;
            END_IF;
        END_FOR;
    END_IF;
END_FOR;

(* 4. palletising robot *)
in_zone_at_start := Robot_In_Zone;
Robot_Fault := inj_robot_fault;
Robot_Ready := NOT inj_robot_not_ready AND NOT inj_robot_fault;
IF NOT inj_robot_fault THEN
    CASE robot_state OF
    0:  Robot_In_Zone := FALSE;
        Robot_Pick_Done := FALSE;
        IF Robot_Ready AND Box_Ready THEN
            robot_state := 1;
            rt := 0;
        END_IF;
    1:  rt := rt + 1;
        IF NOT Box_Ready THEN
            robot_state := 0;
        ELSIF rt >= 30 THEN
            Robot_In_Zone := TRUE;
            robot_state := 2;
            rt := 0;
        END_IF;
    2:  rt := rt + 1;
        IF rt = 50 THEN
            best := 0;
            best_x := -100000.0;
            FOR i := 1 TO 40 DO
                IF boxes[i].active AND (boxes[i].path = 3) AND (boxes[i].x > best_x) THEN
                    best := i;
                    best_x := boxes[i].x;
                END_IF;
            END_FOR;
            IF (best > 0) AND (best_x >= 1440.0) THEN
                boxes[best].active := FALSE;
                IF (boxes[best].dest = 1) AND NOT boxes[best].under THEN
                    lane1_ok := lane1_ok + 1;
                ELSE
                    lane1_wrong := lane1_wrong + 1;
                END_IF;
            ELSE
                empty_picks := empty_picks + 1;
            END_IF;
        END_IF;
        IF (rt >= 100) AND NOT inj_robot_stuck THEN
            Robot_In_Zone := FALSE;
            Robot_Pick_Done := TRUE;
            robot_state := 3;
        END_IF;
    3:  IF NOT Box_Ready THEN
            Robot_Pick_Done := FALSE;
            robot_state := 4;
            rt := 0;
        END_IF;
    4:  rt := rt + 1;
        IF rt >= 100 THEN
            robot_state := 0;
        END_IF;
    END_CASE;
END_IF;

(* 5. lane 1: accumulating conveyor, boxes queue against the end stop *)
IF Lane1_Run THEN
    IF in_zone_at_start THEN
        lane1_while_robot := lane1_while_robot + 1;
    END_IF;
    FOR i := 1 TO 40 DO
        done[i] := FALSE;
    END_FOR;
    limit := 1500.0;
    FOR k := 1 TO 40 DO
        best := 0;
        best_x := -100000.0;
        FOR i := 1 TO 40 DO
            IF boxes[i].active AND (boxes[i].path = 3) AND NOT done[i] AND (boxes[i].x > best_x) THEN
                best := i;
                best_x := boxes[i].x;
            END_IF;
        END_FOR;
        IF best = 0 THEN
            EXIT;
        END_IF;
        done[best] := TRUE;
        target := boxes[best].x + 4.0;
        IF target > limit THEN
            target := limit;
        END_IF;
        IF target > boxes[best].x THEN
            boxes[best].x := target;
        END_IF;
        limit := boxes[best].x - 300.0;
    END_FOR;
END_IF;

(* 6. infeeds, zones and sorter, front box first *)
IF Zone4_Run AND NOT Sorter_Run THEN
    FOR i := 1 TO 40 DO
        IF boxes[i].active AND (boxes[i].path = 0) AND (boxes[i].x > 2400.0) AND (boxes[i].x - 150.0 < 2400.0) THEN
            zone4_alone := zone4_alone + 1;
        END_IF;
    END_FOR;
END_IF;
IF Sorter_Run AND ((p1_pos > 0.0) OR (p2_pos > 0.0)) THEN
    belt_while_out := belt_while_out + 1;
END_IF;
FOR i := 1 TO 40 DO
    done[i] := FALSE;
END_FOR;
nproc := 0;
FOR k := 1 TO 40 DO
    best := 0;
    best_x := -100000.0;
    FOR i := 1 TO 40 DO
        IF boxes[i].active AND (boxes[i].path = 0) AND NOT done[i] AND (boxes[i].x > best_x) THEN
            best := i;
            best_x := boxes[i].x;
        END_IF;
    END_FOR;
    IF best = 0 THEN
        EXIT;
    END_IF;
    done[best] := TRUE;
    c := boxes[best].x - 150.0;
    IF c < 0.0 THEN
        run := ((boxes[best].origin = 1) AND InfeedA_Run) OR ((boxes[best].origin = 2) AND InfeedB_Run);
    ELSIF c < 600.0 THEN
        run := Zone1_Run;
    ELSIF c < 1200.0 THEN
        run := Zone2_Run;
    ELSIF c < 1800.0 THEN
        run := Zone3_Run;
    ELSIF c < 2400.0 THEN
        run := Zone4_Run;
    ELSE
        run := Sorter_Run;
    END_IF;
    limit := 1000000.0;
    FOR j := 1 TO nproc DO
        IF (boxes[proc[j]].origin = boxes[best].origin) OR (boxes[best].merged AND boxes[proc[j]].merged) THEN
            IF boxes[proc[j]].x - 300.0 < limit THEN
                limit := boxes[proc[j]].x - 300.0;
            END_IF;
        END_IF;
    END_FOR;
    IF run AND NOT boxes[best].stuck THEN
        target := boxes[best].x + 4.0;
        IF target > limit THEN
            target := limit;
        END_IF;
        IF target > boxes[best].x THEN
            boxes[best].x := target;
        END_IF;
    END_IF;
    IF (boxes[best].stick_at > 0.0) AND (boxes[best].x >= boxes[best].stick_at) THEN
        boxes[best].stuck := TRUE;
        boxes[best].stick_at := 0.0;
    END_IF;
    was_merged := boxes[best].merged;
    IF boxes[best].x > 0.0 THEN
        boxes[best].merged := TRUE;
    END_IF;
    IF boxes[best].merged AND NOT was_merged THEN
        IF merge_n < 40 THEN
            merge_n := merge_n + 1;
            merge_log[merge_n] := boxes[best].origin;
        END_IF;
        FOR j := 1 TO 40 DO
            IF (j <> best) AND boxes[j].active AND (boxes[j].path = 0) AND boxes[j].merged
               AND (boxes[j].origin <> boxes[best].origin)
               AND (boxes[j].x - 300.0 < boxes[best].x) AND (boxes[j].x > boxes[best].x - 300.0) THEN
                collisions := collisions + 1;
            END_IF;
        END_FOR;
    END_IF;
    IF boxes[best].merged THEN
        mingap := 1000000.0;
        FOR j := 1 TO nproc DO
            IF boxes[proc[j]].merged THEN
                gap := (boxes[proc[j]].x - 300.0) - boxes[best].x;
                IF gap < mingap THEN
                    mingap := gap;
                END_IF;
            END_IF;
        END_FOR;
        IF mingap <= 0.0 THEN
            IF NOT boxes[best].touching THEN
                touches := touches + 1;
            END_IF;
            boxes[best].touching := TRUE;
        ELSE
            boxes[best].touching := FALSE;
        END_IF;
    END_IF;
    nproc := nproc + 1;
    proc[nproc] := best;
END_FOR;

(* 7. boxes riding off the sorter end drop into the reject bin *)
FOR i := 1 TO 40 DO
    IF boxes[i].active AND (boxes[i].path = 0) AND (boxes[i].x - 300.0 > 4400.0) THEN
        boxes[i].active := FALSE;
        IF bin_count >= 6 THEN
            reject_overflow := reject_overflow + 1;
        END_IF;
        bin_count := bin_count + 1;
        IF boxes[i].under THEN
            reject_under := reject_under + 1;
        ELSIF boxes[i].dest = 0 THEN
            reject_noread := reject_noread + 1;
        ELSE
            reject_sortable := reject_sortable + 1;
        END_IF;
    END_IF;
END_FOR;

(* 8. operator actions *)
IF clear_stuck THEN
    FOR i := 1 TO 40 DO
        IF boxes[i].active AND boxes[i].stuck AND NOT boxes[i].hit THEN
            boxes[i].stuck := FALSE;
        END_IF;
    END_FOR;
END_IF;
IF empty_lane2 AND NOT empty_lane2_prev THEN
    lane2_count := 0;
END_IF;
empty_lane2_prev := empty_lane2;
IF empty_reject AND NOT empty_reject_prev THEN
    bin_count := 0;
END_IF;
empty_reject_prev := empty_reject;

(* 9. checkweigher under Zone 3 *)
Weigh_Done := FALSE;
best := 0;
FOR i := 1 TO 40 DO
    IF boxes[i].active AND (boxes[i].path = 0) AND (boxes[i].x - 300.0 <= 1750.0) AND (boxes[i].x >= 1750.0) THEN
        best := i;
    END_IF;
    IF boxes[i].active AND (boxes[i].path = 0) AND (boxes[i].x - 300.0 > 1750.0) AND NOT boxes[i].weighed
       AND NOT boxes[i].wcount AND (boxes[i].x - 300.0 < 2400.0) THEN
        boxes[i].wcount := TRUE;
        unweighed := unweighed + 1;
    END_IF;
END_FOR;
ext := FALSE;
IF best > 0 THEN
    ext := NOT Zone3_Run AND NOT boxes[best].weighed;
END_IF;
IF ext THEN
    IF best = weigh_box THEN
        weigh_t := weigh_t + 1;
    ELSE
        weigh_box := best;
        weigh_t := 1;
    END_IF;
    IF inj_scale_dead THEN
        weigh_t := 0;                (* a dead scale starts again from zero once repaired *)
    END_IF;
    IF (weigh_t >= 50) AND NOT inj_scale_dead THEN
        boxes[best].weighed := TRUE;
        Weigh_Done := TRUE;
        Weight_OK := NOT boxes[best].under;
    END_IF;
ELSE
    weigh_t := 0;
    weigh_box := 0;
END_IF;

(* 10. sensors *)
PE_InfeedA := FALSE;
PE_InfeedB := FALSE;
PE_Zone1 := FALSE;
PE_Zone2 := FALSE;
PE_Zone3 := FALSE;
PE_Zone4 := FALSE;
PE_Sorter_Entry := FALSE;
PE_Pusher1 := FALSE;
PE_Pusher2 := FALSE;
PE_Reject := FALSE;
PE_Lane1_Entry := FALSE;
PE_Pick := FALSE;
lane1_boxes := 0;
line_boxes := 0;
newestA := 0;
newestB := 0;
lastA_rear := 10000.0;
lastB_rear := 10000.0;
FOR k := 1 TO 4 DO
    zc[k] := 0;
END_FOR;
Scan_Done := FALSE;
IF scan_t > 0 THEN
    scan_t := scan_t - 1;
    IF (scan_t = 0) AND NOT inj_scanner_dead THEN
        Scan_Done := TRUE;
        Scan_Code := scan_next;
    END_IF;
END_IF;
FOR i := 1 TO 40 DO
    IF boxes[i].active AND (boxes[i].path = 3) THEN
        lane1_boxes := lane1_boxes + 1;
        IF (boxes[i].x - 300.0 <= 150.0) AND (boxes[i].x >= 150.0) THEN
            PE_Lane1_Entry := TRUE;
        END_IF;
        IF boxes[i].x >= 1450.0 THEN
            PE_Pick := TRUE;
        END_IF;
    END_IF;
    IF boxes[i].active AND (boxes[i].path = 0) THEN
        line_boxes := line_boxes + 1;
        IF (boxes[i].x - 300.0 <= -50.0) AND (boxes[i].x >= -50.0) THEN
            IF boxes[i].origin = 1 THEN
                PE_InfeedA := TRUE;
            ELSE
                PE_InfeedB := TRUE;
            END_IF;
        END_IF;
        IF (boxes[i].x - 300.0 <= 550.0) AND (boxes[i].x >= 550.0) THEN
            PE_Zone1 := TRUE;
        END_IF;
        IF (boxes[i].x - 300.0 <= 1150.0) AND (boxes[i].x >= 1150.0) THEN
            PE_Zone2 := TRUE;
        END_IF;
        IF (boxes[i].x - 300.0 <= 1750.0) AND (boxes[i].x >= 1750.0) THEN
            PE_Zone3 := TRUE;
        END_IF;
        IF (boxes[i].x - 300.0 <= 2350.0) AND (boxes[i].x >= 2350.0) THEN
            PE_Zone4 := TRUE;
            IF NOT boxes[i].scanned THEN
                boxes[i].scanned := TRUE;
                scan_t := 10;
                scan_next := boxes[i].dest;
            END_IF;
        END_IF;
        IF (boxes[i].x - 300.0 <= 2700.0) AND (boxes[i].x >= 2700.0) THEN
            PE_Sorter_Entry := TRUE;
        END_IF;
        IF (boxes[i].x - 300.0 <= 3050.0) AND (boxes[i].x >= 3050.0) THEN
            PE_Pusher1 := TRUE;
        END_IF;
        IF (boxes[i].x - 300.0 <= 3750.0) AND (boxes[i].x >= 3750.0) THEN
            PE_Pusher2 := TRUE;
        END_IF;
        IF (boxes[i].x - 300.0 <= 4400.0) AND (boxes[i].x >= 4400.0) THEN
            PE_Reject := TRUE;
        END_IF;
        c := boxes[i].x - 150.0;
        IF (c >= 0.0) AND (c < 2400.0) THEN
            k := REAL_TO_INT(c / 600.0 - 0.5) + 1;
            IF (k >= 1) AND (k <= 4) THEN
                zc[k] := zc[k] + 1;
            END_IF;
        END_IF;
        IF (boxes[i].x - 300.0 < 0.0) THEN
            IF (boxes[i].origin = 1) AND (boxes[i].seq > newestA) THEN
                newestA := boxes[i].seq;
                lastA_rear := boxes[i].x - 300.0;
            ELSIF (boxes[i].origin = 2) AND (boxes[i].seq > newestB) THEN
                newestB := boxes[i].seq;
                lastB_rear := boxes[i].x - 300.0;
            END_IF;
        END_IF;
    END_IF;
END_FOR;
FOR k := 1 TO 4 DO
    IF zc[k] > 1 THEN
        zone_double := zone_double + 1;
    END_IF;
END_FOR;
Lane2_Full := lane2_count >= 4;
Reject_Full := bin_count >= 6;
Pusher1_Retracted := p1_pos <= 0.0;
Pusher1_Extended := p1_pos >= 1.0;
Pusher2_Retracted := p2_pos <= 0.0;
Pusher2_Extended := p2_pos >= 1.0;
IF inj_p1_both THEN
    Pusher1_Retracted := TRUE;
    Pusher1_Extended := TRUE;
END_IF;
END_FUNCTION_BLOCK


(* Test rig: wires the plant to the program under test, feeds boxes into both infeeds, and exposes
   the operator panel in plain positive logic (TRUE = pressed / open / manual). One call = one scan. *)
FUNCTION_BLOCK ZZSim_CellRig
VAR_INPUT
    start_pressed : BOOL;
    stop_pressed : BOOL;
    reset_pressed : BOOL;
    estop_pressed : BOOL;
    guard_sorter_open : BOOL;
    guard_robot_open : BOOL;
    manual : BOOL;
    jog_pressed : BOOL;
    jog_select : INT;
    feedA_count : INT;
    feedA_dest : ARRAY[1..20] OF INT;
    feedB_count : INT;
    feedB_dest : ARRAY[1..20] OF INT;
    feed_gap : REAL := 300.0;            (* mm between boxes arriving on one infeed (front of the new box to the rear of the last) *)
    inj_p1_stuck : BOOL;
    inj_p2_stuck : BOOL;
    inj_p1_both : BOOL;
    inj_stick_next : BOOL;
    stick_pos : REAL := 1160.0;
    inj_scanner_dead : BOOL;
    robot_not_ready : BOOL;
    robot_fault : BOOL;
    robot_stuck : BOOL;
    empty_lane2 : BOOL;
    empty_reject : BOOL;
    clear_stuck : BOOL;
    operator_empties : BOOL := TRUE;     (* an attentive operator empties the chute at 3 boxes and the bin at 5 *)
    prefill_lane2 : INT;
    prefill_bin : INT;
    inj_scale_dead : BOOL;
END_VAR
VAR_OUTPUT
    fedA : INT;
    fedB : INT;
END_VAR
VAR
    plant : ZZSim_CellPlant;
    ctrl : CellControl;
    spawnA : BOOL;
    spawnB : BOOL;
    destA : INT;
    destB : INT;
    empty2 : BOOL;
    emptyR : BOOL;
END_VAR

spawnA := FALSE;
IF (fedA < feedA_count) AND (fedA < 20) AND (plant.lastA_rear >= -1200.0 + feed_gap) THEN
    fedA := fedA + 1;
    spawnA := TRUE;
    destA := feedA_dest[fedA];
END_IF;
spawnB := FALSE;
IF (fedB < feedB_count) AND (fedB < 20) AND (plant.lastB_rear >= -1200.0 + feed_gap) THEN
    fedB := fedB + 1;
    spawnB := TRUE;
    destB := feedB_dest[fedB];
END_IF;

empty2 := empty_lane2 OR (operator_empties AND (plant.lane2_count >= 3));
emptyR := empty_reject OR (operator_empties AND (plant.bin_count >= 5));

plant(InfeedA_Run := ctrl.InfeedA_Run, InfeedB_Run := ctrl.InfeedB_Run,
      Zone1_Run := ctrl.Zone1_Run, Zone2_Run := ctrl.Zone2_Run, Zone3_Run := ctrl.Zone3_Run, Zone4_Run := ctrl.Zone4_Run,
      Sorter_Run := ctrl.Sorter_Run, Pusher1_Extend := ctrl.Pusher1_Extend, Pusher2_Extend := ctrl.Pusher2_Extend,
      Lane1_Run := ctrl.Lane1_Run, Box_Ready := ctrl.Box_Ready,
      spawnA := spawnA, spawnA_dest := destA, spawnB := spawnB, spawnB_dest := destB,
      inj_p1_stuck := inj_p1_stuck, inj_p2_stuck := inj_p2_stuck, inj_p1_both := inj_p1_both,
      inj_stick_next := inj_stick_next, stick_pos := stick_pos, inj_scanner_dead := inj_scanner_dead,
      inj_robot_not_ready := robot_not_ready, inj_robot_fault := robot_fault, inj_robot_stuck := robot_stuck,
      empty_lane2 := empty2, empty_reject := emptyR, clear_stuck := clear_stuck,
      prefill_lane2 := prefill_lane2, prefill_bin := prefill_bin, inj_scale_dead := inj_scale_dead);
inj_stick_next := FALSE;

ctrl(Start_PB := start_pressed, Stop_PB := NOT stop_pressed, Reset_PB := reset_pressed,
     EStop_OK := NOT estop_pressed, Guard_Sorter_Closed := NOT guard_sorter_open,
     Guard_Robot_Closed := NOT guard_robot_open, Mode_Auto := NOT manual,
     Jog_PB := jog_pressed, Jog_Select := jog_select,
     PE_InfeedA := plant.PE_InfeedA, PE_InfeedB := plant.PE_InfeedB,
     PE_Zone1 := plant.PE_Zone1, PE_Zone2 := plant.PE_Zone2, PE_Zone3 := plant.PE_Zone3, PE_Zone4 := plant.PE_Zone4,
     PE_Sorter_Entry := plant.PE_Sorter_Entry, Scan_Done := plant.Scan_Done, Scan_Code := plant.Scan_Code,
     PE_Pusher1 := plant.PE_Pusher1, PE_Pusher2 := plant.PE_Pusher2, PE_Reject := plant.PE_Reject,
     Pusher1_Retracted := plant.Pusher1_Retracted, Pusher1_Extended := plant.Pusher1_Extended,
     Pusher2_Retracted := plant.Pusher2_Retracted, Pusher2_Extended := plant.Pusher2_Extended,
     PE_Lane1_Entry := plant.PE_Lane1_Entry, PE_Pick := plant.PE_Pick,
     Lane2_Full := plant.Lane2_Full, Reject_Full := plant.Reject_Full,
     Robot_Ready := plant.Robot_Ready, Robot_In_Zone := plant.Robot_In_Zone,
     Robot_Pick_Done := plant.Robot_Pick_Done, Robot_Fault := plant.Robot_Fault,
     Weigh_Done := plant.Weigh_Done, Weight_OK := plant.Weight_OK);
END_FUNCTION_BLOCK
