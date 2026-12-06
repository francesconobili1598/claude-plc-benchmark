(* Reference program: written by the benchmark builder only to prove that every test can be
   passed from the spec. Never shown to the model under test. *)

FUNCTION_BLOCK SorterControl
VAR_INPUT
    Start_PB : BOOL;
    Stop_PB : BOOL;
    Reset_PB : BOOL;
    EStop_OK : BOOL;
    Guard_Closed : BOOL;
    PE_Entry : BOOL;
    PE_Low : BOOL;
    PE_High : BOOL;
    PE_Pusher : BOOL;
    Pusher_Retracted : BOOL;
    Pusher_Extended : BOOL;
END_VAR
VAR_OUTPUT
    Conveyor_Run : BOOL;
    Pusher_Extend : BOOL;
    Lamp_Green : BOOL;
    Lamp_Amber : BOOL;
    Lamp_Red : BOOL;
    Fault_Code : INT;
END_VAR
VAR
    initialised : BOOL;
    start_prev : BOOL;
    reset_prev : BOOL;
    low_prev : BOOL;
    pusher_prev : BOOL;
    running : BOOL;
    tall_seen : BOOL;
    fifo : ARRAY[0..15] OF BOOL;
    head : INT;
    count : INT;
    push_pending : BOOL;
    push_step : INT;
    t_extend : TON;
    t_retract : TON;
    t_sensor : TON;
    t_jam_entry : TON;
    t_jam_low : TON;
    t_jam_pusher : TON;
    belt : BOOL;
END_VAR

IF NOT initialised THEN
    initialised := TRUE;
    start_prev := TRUE;   (* a Start held at power-up is not a press *)
    reset_prev := TRUE;
    low_prev := PE_Low;
    pusher_prev := PE_Pusher;
END_IF;

(* ---- faults (latched) ---- *)
IF NOT EStop_OK THEN
    Fault_Code := 1;
ELSIF NOT Guard_Closed THEN
    IF Fault_Code = 0 THEN
        Fault_Code := 2;
    END_IF;
END_IF;

t_sensor(IN := Pusher_Extended AND Pusher_Retracted, PT := T#100ms);
IF t_sensor.Q AND Fault_Code = 0 THEN
    Fault_Code := 5;
END_IF;

(* ---- reset and start ---- *)
IF Reset_PB AND NOT reset_prev THEN
    IF EStop_OK AND Guard_Closed AND NOT (Pusher_Extended AND Pusher_Retracted) THEN
        Fault_Code := 0;
    END_IF;
END_IF;
reset_prev := Reset_PB;

IF Fault_Code <> 0 OR NOT Stop_PB THEN
    running := FALSE;
ELSIF Start_PB AND NOT start_prev AND EStop_OK AND Guard_Closed THEN
    running := TRUE;
END_IF;
start_prev := Start_PB;

(* ---- tracking: measure height at the height station, queue it, read it at the pusher ---- *)
IF PE_Low THEN
    IF NOT low_prev THEN
        tall_seen := FALSE;
    END_IF;
    IF PE_High THEN
        tall_seen := TRUE;
    END_IF;
ELSIF low_prev THEN
    IF count < 16 THEN
        fifo[(head + count) MOD 16] := tall_seen;
        count := count + 1;
    END_IF;
END_IF;
low_prev := PE_Low;

IF PE_Pusher AND NOT pusher_prev THEN
    IF count > 0 THEN
        IF fifo[head] THEN
            push_pending := TRUE;
            push_step := 0;
        END_IF;
        head := (head + 1) MOD 16;
        count := count - 1;
    END_IF;
END_IF;
pusher_prev := PE_Pusher;

(* ---- push sequence: only with the belt stopped; restarts from the top after any stop ---- *)
IF NOT running THEN
    push_step := 0;
END_IF;
Pusher_Extend := FALSE;
IF running AND push_pending THEN
    IF push_step = 0 THEN
        Pusher_Extend := TRUE;
        IF Pusher_Extended THEN
            push_step := 1;
            Pusher_Extend := FALSE;
        END_IF;
    ELSIF push_step = 1 THEN
        IF Pusher_Retracted THEN
            push_pending := FALSE;
            push_step := 0;
        END_IF;
    END_IF;
END_IF;

t_extend(IN := Pusher_Extend AND NOT Pusher_Extended, PT := T#1s);
t_retract(IN := running AND push_pending AND (push_step = 1) AND NOT Pusher_Retracted, PT := T#1s);
IF (t_extend.Q OR t_retract.Q) AND Fault_Code = 0 THEN
    Fault_Code := 3;
END_IF;

belt := running AND NOT push_pending AND Pusher_Retracted;

t_jam_entry(IN := belt AND PE_Entry, PT := T#3s);
t_jam_low(IN := belt AND PE_Low, PT := T#3s);
t_jam_pusher(IN := belt AND PE_Pusher, PT := T#3s);
IF (t_jam_entry.Q OR t_jam_low.Q OR t_jam_pusher.Q) AND Fault_Code = 0 THEN
    Fault_Code := 4;
END_IF;

(* ---- outputs: any fault drops everything in this scan ---- *)
IF Fault_Code <> 0 THEN
    running := FALSE;
    belt := FALSE;
    Pusher_Extend := FALSE;
END_IF;
Conveyor_Run := belt;
Lamp_Green := running;
Lamp_Red := Fault_Code <> 0;
Lamp_Amber := NOT running AND Fault_Code = 0;
END_FUNCTION_BLOCK
