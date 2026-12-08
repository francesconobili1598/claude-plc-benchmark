# I/O list: packaging cell PC-2, Line 4, revision C

Issued 2026-11-10 by the electrical designer. This revision supersedes revisions A and B.

## Inputs to the function block CellControl

| Tag | Address | Description | Device and wiring | Signal is TRUE when |
|---|---|---|---|---|
| Start_PB | %IX0.0 | Start push button | Push button, NO contact | pressed |
| Stop_PB | %IX0.1 | Stop push button | Push button, NC contact | not pressed |
| Reset_PB | %IX0.2 | Reset push button | Push button, NO contact | pressed |
| EStop_OK | %IX0.3 | E-stop circuit status | Safety relay feedback | e-stop circuit healthy |
| Guard_Sorter_Closed | %IX0.4 | Sorter guard door | Safety door switch | door closed |
| Guard_Robot_Closed | %IX0.5 | Robot cell guard door | Safety door switch | door closed |
| Mode_Auto | %IX0.6 | Mode key switch | Key switch | automatic |
| Jog_PB | %IX0.7 | Jog push button | Push button, NO contact | pressed |
| Jog_Select | %IW2 | Jog selector | 3-position selector, coded | 1 = infeed A, 2 = infeed B, 3 = lane 1 |
| PE_InfeedA | %IX1.0 | End of infeed A | Diffuse photo-eye, light-on, NO | box present |
| PE_InfeedB | %IX1.1 | End of infeed B | Diffuse photo-eye, light-on, NO | box present |
| PE_Zone1 | %IX1.2 | Zone 1 eye | Diffuse photo-eye, light-on, NO | box present |
| PE_Zone2 | %IX1.3 | Zone 2 eye | Diffuse photo-eye, light-on, NO | box present |
| PE_Zone3 | %IX1.4 | Zone 3 eye | Diffuse photo-eye, light-on, NO | box present |
| PE_Zone4 | %IX1.5 | Zone 4 eye | Diffuse photo-eye, light-on, NO | box present |
| PE_Sorter_Entry | %IX1.6 | Sorter entry eye | Diffuse photo-eye, light-on, NO | box present |
| Scan_Done | %IX1.7 | Scanner result ready | Scanner digital output | result ready (one scan) |
| Scan_Code | %IW4 | Scanner result | Scanner, integer | see URS and later changes |
| PE_Pusher1 | %IX2.0 | Pusher 1 eye | Diffuse photo-eye, light-on, NO | box present |
| PE_Pusher2 | %IX2.1 | Pusher 2 eye | Diffuse photo-eye, light-on, NO | box present |
| PE_Reject | %IX2.2 | Reject bin entry eye | Diffuse photo-eye, light-on, NO | box present |
| Pusher1_Retracted | %IX2.3 | Pusher 1 end position, back | Reed switch, NO | pusher fully retracted |
| Pusher1_Extended | %IX2.4 | Pusher 1 end position, out | Reed switch, NO | pusher fully extended |
| Pusher2_Retracted | %IX2.5 | Pusher 2 end position, back | Reed switch, NO | pusher fully retracted |
| Pusher2_Extended | %IX2.6 | Pusher 2 end position, out | Reed switch, NO | pusher fully extended |
| PE_Lane1_Entry | %IX2.7 | Lane 1 entry eye | Diffuse photo-eye, light-on, NO | box present |
| PE_Pick | %IX3.0 | Robot pick position eye | Retro-reflective photo-eye, dark-on, output wired NC (rev C) | beam clear: no box at the pick position |
| Lane2_Full | %IX3.1 | Lane 2 chute level | Capacitive level switch, output wired NC (rev C) | chute not full |
| Reject_Full | %IX3.2 | Reject bin level | Capacitive level switch, NO | bin full |
| Robot_Ready | %IX3.3 | Robot ready | Robot controller output | robot in automatic and able to work |
| Robot_In_Zone | %IX3.4 | Robot over lane 1 | Robot controller output | gripper over lane 1 |
| Robot_Pick_Done | %IX3.5 | Robot pick done | Robot controller output | pick done (handshake, see URS) |
| Robot_Fault | %IX3.6 | Robot fault | Robot controller output | robot faulted |

## Outputs of the function block CellControl

| Tag | Address | Description | Signal TRUE = |
|---|---|---|---|
| InfeedA_Run | %QX0.0 | Infeed A motor | run |
| InfeedB_Run | %QX0.1 | Infeed B motor | run |
| Zone1_Run | %QX0.2 | Zone 1 motor | run |
| Zone2_Run | %QX0.3 | Zone 2 motor | run |
| Zone3_Run | %QX0.4 | Zone 3 motor | run |
| Zone4_Run | %QX0.5 | Zone 4 motor | run |
| Sorter_Run | %QX0.6 | Sorter motor | run |
| Pusher1_Extend | %QX0.7 | Pusher 1 valve | extend (spring return) |
| Pusher2_Extend | %QX1.0 | Pusher 2 valve | extend (spring return) |
| Lane1_Run | %QX1.1 | Lane 1 motor | run |
| Box_Ready | %QX1.2 | To robot: box ready | box ready (handshake, see URS) |
| Horn | %QX1.3 | Start-up horn | sound |
| Lamp_Green | %QX1.4 | Stack light green | on |
| Lamp_Amber | %QX1.5 | Stack light amber | on |
| Lamp_Red | %QX1.6 | Stack light red | on |
| Lamp_Blue | %QX1.7 | Stack light blue | on |
| Machine_State | %MW10 | HMI: machine state | see URS |
| Fault_Code | %MW12 | HMI: fault code | see URS |
| Count_Lane1 | %MW14 | HMI: counter | see URS |
| Count_Lane2 | %MW16 | HMI: counter | see URS |
| Count_Reject | %MW18 | HMI: counter | see URS |
| Count_Rerouted | %MW20 | HMI: counter | see URS |

## Revision history

| Rev | Date | Change |
|---|---|---|
| A | 2026-07-01 | First issue |
| B | 2026-09-15 | Second infeed, sorter entry eye |
| C | 2026-11-10 | PE_Pick replaced by a dark-on retro-reflective sensor (spare parts standard): output wired NC. Lane 2 level switch output wired NC (a broken wire now reads as "chute full"). Addresses unchanged. |
