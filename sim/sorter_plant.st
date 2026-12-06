(* Simulated sorting station: conveyor, two height photo-eyes, pusher, two lanes.
   Stepped once per 10 ms scan, before the controller. Everything here is the plant,
   not the program under test. Units: mm, s.

   Layout along the belt (box front edge x, box length 200 mm, boxes travel +x):
     PE_Entry   at  300
     PE_Low     at  800  (any box)    PE_High at 800 (tall boxes only)
     PE_Pusher  at 1500  (blocked from front edge 1500: box centre at the pusher, 1400)
     pusher pad covers 1250..1550; a push succeeds if the box centre is within +-50 mm of 1400
     belt end   at 2200  (a box whose rear passes 2200 drops into lane A)
   Belt speed 200 mm/s (2 mm per scan). Pusher stroke 0.4 s each way, spring return. *)

TYPE Sim_Box :
STRUCT
    active : BOOL;
    tall : BOOL;
    stuck : BOOL;
    stick_at_height : BOOL;
    hit : BOOL;
    x : REAL;
END_STRUCT;
END_TYPE

FUNCTION_BLOCK Sim_SorterPlant
VAR_INPUT
    Conveyor_Run : BOOL;
    Pusher_Extend : BOOL;
    spawn : BOOL;               (* rising edge: put a box at the belt start *)
    spawn_tall : BOOL;
    inj_pusher_stuck : BOOL;    (* pusher jams half way out *)
    inj_stick_next_box : BOOL;  (* the next box spawned jams at the height station *)
    inj_sensor_both : BOOL;     (* both pusher end sensors read TRUE *)
    clear_stuck : BOOL;         (* operator removes jammed boxes *)
END_VAR
VAR_OUTPUT
    PE_Entry : BOOL;
    PE_Low : BOOL;
    PE_High : BOOL;
    PE_Pusher : BOOL;
    Pusher_Retracted : BOOL;
    Pusher_Extended : BOOL;
    laneA_ok : INT;
    laneA_wrong : INT;
    laneB_ok : INT;
    laneB_wrong : INT;
    bad_push : INT;            (* pusher hit a box that was not in position *)
    belt_while_out : INT;      (* scans the belt ran while the pusher was not fully retracted *)
    boxes_on_belt : INT;
    last_rear : REAL;          (* rear edge of the newest box on the belt; 10000 if none *)
    pusher_pos : REAL;         (* 0 = retracted, 1 = extended *)
END_VAR
VAR
    boxes : ARRAY[1..12] OF Sim_Box;
    i : INT;
    k : INT;
    best : INT;
    newest : INT;
    spawn_prev : BOOL;
    stick_armed : BOOL;
    done : ARRAY[1..12] OF BOOL;
    ahead_rear : REAL;
    target : REAL;
    best_x : REAL;
    c : REAL;
    order : ARRAY[1..12] OF INT;
    seq : INT;
    seq_of : ARRAY[1..12] OF INT;
    newest_seq : INT;
END_VAR

(* 1. spawn on a rising edge *)
IF inj_stick_next_box THEN
    stick_armed := TRUE;
END_IF;
IF spawn AND NOT spawn_prev THEN
    FOR i := 1 TO 12 DO
        IF NOT boxes[i].active THEN
            boxes[i].active := TRUE;
            boxes[i].tall := spawn_tall;
            boxes[i].stuck := FALSE;
            boxes[i].hit := FALSE;
            boxes[i].x := 0.0;
            boxes[i].stick_at_height := stick_armed;
            stick_armed := FALSE;
            seq := seq + 1;
            seq_of[i] := seq;
            EXIT;
        END_IF;
    END_FOR;
END_IF;
spawn_prev := spawn;

(* 2. pusher cylinder, spring return *)
IF Pusher_Extend THEN
    pusher_pos := pusher_pos + 0.025;
    IF inj_pusher_stuck AND pusher_pos > 0.5 THEN
        pusher_pos := 0.5;
    END_IF;
    IF pusher_pos > 1.0 THEN
        pusher_pos := 1.0;
    END_IF;
ELSE
    pusher_pos := pusher_pos - 0.025;
    IF pusher_pos < 0.0 THEN
        pusher_pos := 0.0;
    END_IF;
END_IF;

(* 3. pusher at full stroke: push the box in position, jam a box out of position *)
IF pusher_pos >= 1.0 THEN
    FOR i := 1 TO 12 DO
        IF boxes[i].active AND (boxes[i].x > 1250.0) AND (boxes[i].x - 200.0 < 1550.0) THEN
            c := boxes[i].x - 100.0;
            IF (c >= 1350.0) AND (c <= 1450.0) AND NOT boxes[i].stuck THEN
                boxes[i].active := FALSE;
                IF boxes[i].tall THEN
                    laneB_ok := laneB_ok + 1;
                ELSE
                    laneB_wrong := laneB_wrong + 1;
                END_IF;
            ELSIF NOT boxes[i].hit THEN
                boxes[i].hit := TRUE;
                boxes[i].stuck := TRUE;
                bad_push := bad_push + 1;
            END_IF;
        END_IF;
    END_FOR;
END_IF;

(* 4. belt motion, front box first; boxes queue behind a stopped box *)
IF Conveyor_Run THEN
    IF pusher_pos > 0.0 THEN
        belt_while_out := belt_while_out + 1;
    END_IF;
    FOR i := 1 TO 12 DO
        done[i] := FALSE;
    END_FOR;
    ahead_rear := 100000.0;
    FOR k := 1 TO 12 DO
        best := 0;
        best_x := -100000.0;
        FOR i := 1 TO 12 DO
            IF boxes[i].active AND NOT done[i] AND (boxes[i].x > best_x) THEN
                best := i;
                best_x := boxes[i].x;
            END_IF;
        END_FOR;
        IF best = 0 THEN
            EXIT;
        END_IF;
        done[best] := TRUE;
        IF NOT boxes[best].stuck THEN
            target := boxes[best].x + 2.0;
            IF target > ahead_rear THEN
                target := ahead_rear;
            END_IF;
            IF target > boxes[best].x THEN
                boxes[best].x := target;
            END_IF;
            IF boxes[best].stick_at_height AND (boxes[best].x >= 850.0) THEN
                boxes[best].stuck := TRUE;
                boxes[best].stick_at_height := FALSE;
            END_IF;
        END_IF;
        ahead_rear := boxes[best].x - 200.0;
    END_FOR;
END_IF;

(* 5. boxes leaving the belt end drop into lane A *)
FOR i := 1 TO 12 DO
    IF boxes[i].active AND (boxes[i].x - 200.0 > 2200.0) THEN
        boxes[i].active := FALSE;
        IF boxes[i].tall THEN
            laneA_wrong := laneA_wrong + 1;
        ELSE
            laneA_ok := laneA_ok + 1;
        END_IF;
    END_IF;
END_FOR;

(* 6. operator clears jammed boxes *)
IF clear_stuck THEN
    FOR i := 1 TO 12 DO
        IF boxes[i].active AND boxes[i].stuck THEN
            boxes[i].active := FALSE;
        END_IF;
    END_FOR;
END_IF;

(* 7. sensors *)
PE_Entry := FALSE;
PE_Low := FALSE;
PE_High := FALSE;
PE_Pusher := FALSE;
boxes_on_belt := 0;
last_rear := 10000.0;
newest_seq := 0;
FOR i := 1 TO 12 DO
    IF boxes[i].active THEN
        boxes_on_belt := boxes_on_belt + 1;
        IF (boxes[i].x - 200.0 <= 300.0) AND (boxes[i].x >= 300.0) THEN
            PE_Entry := TRUE;
        END_IF;
        IF (boxes[i].x - 200.0 <= 800.0) AND (boxes[i].x >= 800.0) THEN
            PE_Low := TRUE;
            IF boxes[i].tall THEN
                PE_High := TRUE;
            END_IF;
        END_IF;
        IF (boxes[i].x - 200.0 <= 1500.0) AND (boxes[i].x >= 1500.0) THEN
            PE_Pusher := TRUE;
        END_IF;
        IF seq_of[i] > newest_seq THEN
            newest_seq := seq_of[i];
            last_rear := boxes[i].x - 200.0;
        END_IF;
    END_IF;
END_FOR;
Pusher_Retracted := pusher_pos <= 0.0;
Pusher_Extended := pusher_pos >= 1.0;
IF inj_sensor_both THEN
    Pusher_Retracted := TRUE;
    Pusher_Extended := TRUE;
END_IF;
END_FUNCTION_BLOCK


(* Test rig: wires the plant to the program under test, feeds boxes, and exposes
   operator buttons in plain positive logic (TRUE = pressed / open). One call = one scan. *)
FUNCTION_BLOCK Sim_Rig
VAR_INPUT
    start_pressed : BOOL;
    stop_pressed : BOOL;
    reset_pressed : BOOL;
    estop_pressed : BOOL;
    guard_open : BOOL;
    feed_count : INT;                  (* boxes to feed *)
    feed_tall : ARRAY[1..12] OF BOOL;  (* box n is tall *)
    feed_gap : REAL := 300.0;          (* mm between boxes *)
    inj_pusher_stuck : BOOL;
    inj_stick_next_box : BOOL;
    inj_sensor_both : BOOL;
    clear_stuck : BOOL;
END_VAR
VAR_OUTPUT
    conveyor : BOOL;
    pusher : BOOL;
    green : BOOL;
    amber : BOOL;
    red : BOOL;
    fault : INT;
    laneA_ok : INT;
    laneA_wrong : INT;
    laneB_ok : INT;
    laneB_wrong : INT;
    bad_push : INT;
    belt_while_out : INT;
    boxes_on_belt : INT;
    fed : INT;
    pe_pusher : BOOL;
END_VAR
VAR
    plant : Sim_SorterPlant;
    ctrl : SorterControl;
    spawn : BOOL;
    spawn_tall : BOOL;
END_VAR

spawn := FALSE;
IF (fed < feed_count) AND (fed < 12) AND (plant.last_rear >= feed_gap) THEN
    fed := fed + 1;
    spawn := TRUE;
    spawn_tall := feed_tall[fed];
END_IF;

plant(Conveyor_Run := ctrl.Conveyor_Run, Pusher_Extend := ctrl.Pusher_Extend,
      spawn := spawn, spawn_tall := spawn_tall,
      inj_pusher_stuck := inj_pusher_stuck, inj_stick_next_box := inj_stick_next_box,
      inj_sensor_both := inj_sensor_both, clear_stuck := clear_stuck);
inj_stick_next_box := FALSE;

ctrl(Start_PB := start_pressed, Stop_PB := NOT stop_pressed, Reset_PB := reset_pressed,
     EStop_OK := NOT estop_pressed, Guard_Closed := NOT guard_open,
     PE_Entry := plant.PE_Entry, PE_Low := plant.PE_Low, PE_High := plant.PE_High,
     PE_Pusher := plant.PE_Pusher,
     Pusher_Retracted := plant.Pusher_Retracted, Pusher_Extended := plant.Pusher_Extended);

conveyor := ctrl.Conveyor_Run;
pusher := ctrl.Pusher_Extend;
green := ctrl.Lamp_Green;
amber := ctrl.Lamp_Amber;
red := ctrl.Lamp_Red;
fault := ctrl.Fault_Code;
laneA_ok := plant.laneA_ok;
laneA_wrong := plant.laneA_wrong;
laneB_ok := plant.laneB_ok;
laneB_wrong := plant.laneB_wrong;
bad_push := plant.bad_push;
belt_while_out := plant.belt_while_out;
boxes_on_belt := plant.boxes_on_belt;
pe_pusher := plant.PE_Pusher;
END_FUNCTION_BLOCK
