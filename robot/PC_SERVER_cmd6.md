# PC_SERVER: command 6, joint move given as joint angles

PC_SERVER copies the arm configuration of where the robot *is* (`PR[30]=LPOS`), so it cannot switch
between the photo pose (wrist J4 ~ 180) and the vertical work pose (J4 ~ 0): MOTN-018 / MOTN-017.
A target given as **joint angles** carries its configuration, so command 6 solves it.

Add on the tablet (Edit PC_SERVER):

After line 8 (`IF R[31]=5,JMP LBL[50] ;`):

    IF R[31]=6,JMP LBL[60] ;

Before `LBL[90] ;` (after the `LBL[50]` block's `UFRAME_NUM=0 ;`, add a jump first so the vision block does not fall into it):

    JMP LBL[90] ;
    LBL[60] ;
    PR[31]=JPOS    ;
    PR[31,1]=R[32]    ;
    PR[31,2]=R[33]    ;
    PR[31,3]=R[34]    ;
    PR[31,4]=R[35]    ;
    PR[31,5]=R[36]    ;
    PR[31,6]=R[37]    ;
    J PR[31] 20% FINE    ;

Then set `joint_cmd: true` in robot/config.yaml.
