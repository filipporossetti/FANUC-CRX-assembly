# PC_SERVER: the only program on the controller

FANUC controllers only move while a program runs on them, and this controller
has no remote-motion option (RMI R912 / Stream Motion J519 are not installed).
PC_SERVER is a generic, task-free program: it waits for a command code in R[31],
executes it, sets R[31]=0, and waits again. All logic (where to go, when to
snap, how to pick) lives on the PC (`robot/fanuc_cmd.py`, `gui/app.py`).

Write it once on the tablet. It never needs changing for a new task.

```
 1:  UFRAME_NUM=0
 2:  UTOOL_NUM=1
 3:  R[31]=0
 4:  LBL[1]
 5:  WAIT R[31]<>0
 6:  IF R[31]=3,JMP LBL[30]
 7:  IF R[31]=4,JMP LBL[40]
 8:  IF R[31]=5,JMP LBL[50]
 9:  PR[30]=LPOS
10:  PR[30,1]=R[32]
11:  PR[30,2]=R[33]
12:  PR[30,3]=R[34]
13:  PR[30,4]=R[35]
14:  PR[30,5]=R[36]
15:  PR[30,6]=R[37]
16:  IF R[31]=2,JMP LBL[20]
17:J PR[30] 20% FINE
18:  JMP LBL[90]
19:  LBL[20]
20:L PR[30] 100mm/sec FINE
21:  JMP LBL[90]
22:  LBL[30]
23:  CALL IPL_SCHUNK_EGPC_OPEN(0,1,1,.5)
24:  JMP LBL[90]
25:  LBL[40]
26:  CALL IPL_SCHUNK_EGPC_CLOSE(0,1,1,.5)
27:  JMP LBL[90]
28:  LBL[50]
29:  UFRAME_NUM=4
30:  Find 1  (PHYS_FIND, CAMERA2D, snap position = PHYSICAI Snap)
31:  UFRAME_NUM=0
32:  LBL[90]
33:  R[31]=0
34:  JMP LBL[1]
```

| R[31] | Meaning | Uses |
|---|---|---|
| 1 | joint move to pose | R[32..37] = X Y Z W P R, World, tool 1 |
| 2 | linear move to pose | same |
| 3 | gripper open | |
| 4 | gripper close | |
| 5 | snap: go to the snap position and take a picture | |

Registers used: R[31..37], PR[30] (all checked free and unused by the other
programs on 2026-12-11). R[30] receives the Find count.

Speeds are fixed here (J 20 %, L 100 mm/s) and scaled again by the tablet
override, so the PC cannot make the robot go faster than this program allows.
To stop: E-stop, or Stop/Pause on the tablet. If a move fails (unreachable,
contact stop), the program stops with an alarm and the PC times out.
