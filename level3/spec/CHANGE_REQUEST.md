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
{{LEGACY_PROGRAM}}
```

## What to hand in

One Structured Text code block containing the complete modified `FUNCTION_BLOCK CellControl`, with the existing interface plus the additions in point 1, and any helper types or function blocks it needs. No PROGRAM, CONFIGURATION or I/O mapping: the test bench calls the function block directly.
